#include "rocker_bogie_hardware/serial_port.hpp"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <cstring>

namespace rocker_bogie_hardware
{

namespace
{

speed_t to_termios_baud(int baud_rate)
{
  switch (baud_rate) {
    case 9600:
      return B9600;
    case 57600:
      return B57600;
    case 115200:
      return B115200;
    case 230400:
      return B230400;
    case 460800:
      return B460800;
    case 921600:
      return B921600;
    case 1000000:
      return B1000000;
    default:
      return B115200;
  }
}

}  // namespace

SerialPort::~SerialPort()
{
  close();
}

bool SerialPort::open(const std::string & device, int baud_rate, std::string & error_out)
{
  close();

  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    error_out = "Failed to open '" + device + "': " + std::strerror(errno);
    return false;
  }

  struct termios tty {};
  if (::tcgetattr(fd_, &tty) != 0) {
    error_out = "tcgetattr failed on '" + device + "': " + std::strerror(errno);
    close();
    return false;
  }

  ::cfmakeraw(&tty);
  tty.c_cflag |= (CS8 | CREAD | CLOCAL);
  tty.c_cflag &= ~static_cast<tcflag_t>(CRTSCTS | HUPCL);
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;

  const speed_t speed = to_termios_baud(baud_rate);
  ::cfsetispeed(&tty, speed);
  ::cfsetospeed(&tty, speed);

  if (::tcsetattr(fd_, TCSANOW, &tty) != 0) {
    error_out = "tcsetattr failed on '" + device + "': " + std::strerror(errno);
    close();
    return false;
  }

  // Assert DTR so ESP32-S3 TinyUSB CDC `if (Serial)` becomes ready; keep RTS de-asserted.
  int dtr = TIOCM_DTR;
  int rts = TIOCM_RTS;
  (void)::ioctl(fd_, TIOCMBIS, &dtr);
  (void)::ioctl(fd_, TIOCMBIC, &rts);

  flush();
  return true;
}

void SerialPort::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  rx_frame_len_ = 0;
}

void SerialPort::flush()
{
  if (fd_ >= 0) {
    ::tcflush(fd_, TCIOFLUSH);
  }
  rx_frame_len_ = 0;
}

bool SerialPort::write_bytes(const uint8_t * data, std::size_t length, int timeout_ms)
{
  if (fd_ < 0 || data == nullptr || length == 0) {
    return false;
  }

  std::size_t sent = 0;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);

  while (sent < length) {
    const ssize_t n = ::write(fd_, data + sent, length - sent);
    if (n > 0) {
      sent += static_cast<std::size_t>(n);
      continue;
    }
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
      const auto now = std::chrono::steady_clock::now();
      if (now >= deadline) {
        return false;
      }
      const int rem_ms = static_cast<int>(
        std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
      struct pollfd pfd {fd_, POLLOUT, 0};
      (void)::poll(&pfd, 1, rem_ms > 0 ? rem_ms : 1);
      continue;
    }
    return false;
  }
  return true;
}

std::size_t SerialPort::read_bytes(uint8_t * dst, std::size_t max_len, int timeout_ms)
{
  if (fd_ < 0 || dst == nullptr || max_len == 0) {
    return 0;
  }

  std::size_t total = 0;
  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);

  while (total < max_len) {
    const auto now = std::chrono::steady_clock::now();
    const int remaining_ms = static_cast<int>(
      std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
    if (remaining_ms <= 0 && total > 0) {
      break;
    }

    struct pollfd pfd {};
    pfd.fd = fd_;
    pfd.events = POLLIN;
    const int wait_ms = total == 0 ? (remaining_ms > 0 ? remaining_ms : 0) : 1;
    const int pr = ::poll(&pfd, 1, wait_ms);
    if (pr <= 0) {
      break;
    }

    const ssize_t n = ::read(fd_, dst + total, max_len - total);
    if (n > 0) {
      total += static_cast<std::size_t>(n);
      continue;
    }
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
      continue;
    }
    break;
  }
  return total;
}

void SerialPort::process_byte(uint8_t byte, const FrameCallback & cb)
{
  if (byte == 0x00) {
    if (rx_frame_len_ > 0) {
      uint8_t decoded[MAX_RAW_PACKET_SIZE]{};
      const std::size_t decoded_len = cobs_decode(rx_frame_buf_, rx_frame_len_, decoded);
      if (decoded_len >= 3 && verify_packet_crc(decoded, decoded_len)) {
        cb(decoded, decoded_len);
      }
      rx_frame_len_ = 0;
    }
    return;
  }

  if (rx_frame_len_ < MAX_COBS_FRAME_SIZE) {
    rx_frame_buf_[rx_frame_len_++] = byte;
  } else {
    // Frame overflow: discard until next 0x00 delimiter
    rx_frame_len_ = 0;
  }
}

std::size_t SerialPort::drain_frames(const FrameCallback & cb)
{
  if (fd_ < 0) {
    return 0;
  }

  std::size_t frames = 0;
  uint8_t chunk[512]{};

  for (;;) {
    const ssize_t n = ::read(fd_, chunk, sizeof(chunk));
    if (n > 0) {
      for (ssize_t i = 0; i < n; ++i) {
        process_byte(chunk[i], [&](const uint8_t * payload, std::size_t len) {
          ++frames;
          cb(payload, len);
        });
      }
      continue;
    }
    if (n < 0 && errno == EINTR) {
      continue;
    }
    break;  // EAGAIN / EWOULDBLOCK / EOF
  }

  return frames;
}

bool SerialPort::wait_for_frame(
  uint8_t expected_msg_id,
  int timeout_ms,
  std::vector<uint8_t> & payload_out)
{
  if (fd_ < 0) {
    return false;
  }

  bool found = false;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);

  auto capture_cb = [&](const uint8_t * payload, std::size_t len) {
      if (!found && len > 0 && payload[0] == expected_msg_id) {
        payload_out.assign(payload, payload + len);
        found = true;
      }
    };

  drain_frames(capture_cb);
  while (!found) {
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      return false;
    }
    const int rem_ms = static_cast<int>(
      std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
    struct pollfd pfd {fd_, POLLIN, 0};
    const int pr = ::poll(&pfd, 1, rem_ms > 0 ? rem_ms : 1);
    if (pr > 0 && (pfd.revents & POLLIN) != 0) {
      drain_frames(capture_cb);
    } else if (pr < 0 && errno != EINTR) {
      return false;
    }
  }
  return true;
}

}  // namespace rocker_bogie_hardware
