#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "rocker_bogie_hardware/protocol.hpp"

namespace rocker_bogie_hardware
{

class SerialPort
{
public:
  using FrameCallback = std::function<void(const uint8_t * payload, std::size_t length)>;

  SerialPort() = default;
  ~SerialPort();

  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  bool open(const std::string & device, int baud_rate, std::string & error_out);
  void close();
  bool is_open() const { return fd_ >= 0; }

  /// Writes all bytes, retrying short writes / EAGAIN up to `timeout_ms`.
  bool write_bytes(const uint8_t * data, std::size_t length, int timeout_ms = 10);

  /// Reads up to `max_len` raw bytes, waiting up to `timeout_ms` for at least 1 byte.
  std::size_t read_bytes(uint8_t * dst, std::size_t max_len, int timeout_ms = 5);

  /// Non-blocking drain of all available bytes; invokes `cb` for every valid CRC-checked COBS frame.
  std::size_t drain_frames(const FrameCallback & cb);

  /// Discards pending input/output kernel buffers and internal RX buffer.
  void flush();

  /// Blocks up to `timeout_ms` waiting for one valid frame with `expected_msg_id`.
  bool wait_for_frame(
    uint8_t expected_msg_id,
    int timeout_ms,
    std::vector<uint8_t> & payload_out);

private:
  int fd_ = -1;
  uint8_t rx_frame_buf_[MAX_COBS_FRAME_SIZE]{};
  std::size_t rx_frame_len_ = 0;

  void process_byte(uint8_t byte, const FrameCallback & cb);
};

}  // namespace rocker_bogie_hardware
