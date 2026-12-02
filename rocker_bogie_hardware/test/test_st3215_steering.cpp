#include <fcntl.h>
#include <gtest/gtest.h>
#include <pty.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/types/hardware_component_params.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "rocker_bogie_hardware/st3215_steering_hardware.hpp"

namespace rocker_bogie_hardware
{
namespace
{

TEST(St3215ProtocolTest, RadTicksRoundTripAndClamp)
{
  EXPECT_EQ(st3215::rad_to_ticks(0.0, 2048, 1), 2048);
  EXPECT_NEAR(st3215::ticks_to_rad(2048, 2048, 1), 0.0, 1e-6);

  const double angle = 0.5;
  const uint16_t ticks_pos = st3215::rad_to_ticks(angle, 2048, 1);
  const uint16_t ticks_neg = st3215::rad_to_ticks(angle, 2048, -1);
  EXPECT_GT(ticks_pos, 2048);
  EXPECT_LT(ticks_neg, 2048);
  EXPECT_NEAR(st3215::ticks_to_rad(ticks_pos, 2048, 1), angle, 0.002);
  EXPECT_NEAR(st3215::ticks_to_rad(ticks_neg, 2048, -1), angle, 0.002);

  EXPECT_EQ(st3215::rad_to_ticks(100.0, 2048, 1), 4095);
  EXPECT_EQ(st3215::rad_to_ticks(-100.0, 2048, 1), 0);
}

TEST(St3215ProtocolTest, SyncWriteAndStatusPacket)
{
  const std::array<uint8_t, 4> ids{1, 2, 3, 4};
  const std::array<uint16_t, 4> ticks{2048, 2500, 1500, 2048};
  const auto pkt = st3215::build_sync_write_pos_speed(ids, ticks, 2400);

  ASSERT_EQ(pkt.size(), 36u);
  EXPECT_EQ(pkt[0], 0xFF);
  EXPECT_EQ(pkt[1], 0xFF);
  EXPECT_EQ(pkt[2], 0xFE);
  EXPECT_EQ(pkt[3], 32);
  EXPECT_EQ(pkt[4], 0x83);
  EXPECT_EQ(pkt[5], st3215::REG_GOAL_POSITION);
  EXPECT_EQ(pkt[6], 6);

  // Build a status packet for servo ID 2 with present position = 2500 (0x09C4)
  std::vector<uint8_t> status{0xFF, 0xFF, 0x02, 0x04, 0x00, 0xC4, 0x09, 0x00};
  status.back() = st3215::checksum(&status[2], status.size() - 3);
  std::vector<uint8_t> params;
  ASSERT_TRUE(st3215::parse_status_packet(status.data(), status.size(), 2, params));
  ASSERT_EQ(params.size(), 2u);
  EXPECT_EQ(params[0], 0xC4);
  EXPECT_EQ(params[1], 0x09);
}

hardware_interface::HardwareInfo make_steering_hw_info(const std::string & yaml_path)
{
  hardware_interface::HardwareInfo info;
  info.name = "St3215SteeringSystem";
  info.type = "system";
  info.hardware_plugin_name = "rocker_bogie_hardware/St3215SteeringHardware";
  info.hardware_parameters["config_file"] = yaml_path;

  const std::array<std::string, 4> names{
    "front_steer_joint_left",
    "rear_steer_joint_left",
    "front_steer_joint_right",
    "rear_steer_joint_right"};
  for (const auto & name : names) {
    hardware_interface::ComponentInfo j;
    j.name = name;
    j.type = "joint";
    hardware_interface::InterfaceInfo cmd;
    cmd.name = hardware_interface::HW_IF_POSITION;
    j.command_interfaces.push_back(cmd);
    hardware_interface::InterfaceInfo st;
    st.name = hardware_interface::HW_IF_POSITION;
    j.state_interfaces.push_back(st);
    info.joints.push_back(j);
  }
  return info;
}

TEST(St3215PluginTest, LifecycleReadWriteOverPty)
{
  int master_fd = -1;
  int slave_fd = -1;
  char slave_name[128]{};
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);
  ::fcntl(master_fd, F_SETFL, O_NONBLOCK);

  const std::string yaml_path = "/tmp/test_st3215_steering.yaml";
  {
    std::ofstream ofs(yaml_path);
    ofs << "st3215_steering:\n"
        << "  serial_port: \"" << slave_name << "\"\n"
        << "  baud_rate: 1000000\n"
        << "  servo_ids: [1, 2, 3, 4]\n"
        << "  center_ticks: [2048, 2048, 2048, 2048]\n"
        << "  direction_signs: [1, 1, 1, 1]\n"
        << "  speed_ticks_per_sec: 2400\n"
        << "  read_timeout_ms: 20\n"
        << "  read_feedback_divider: 1\n";
  }

  std::atomic<bool> running{true};
  std::atomic<bool> saw_sync_write{false};
  std::atomic<uint16_t> last_cmd_id1{0};

  std::thread sim_bus([&]() {
    std::vector<uint8_t> rx;
    uint8_t buf[128];
    while (running.load()) {
      const ssize_t n = ::read(master_fd, buf, sizeof(buf));
      if (n > 0) {
        rx.insert(rx.end(), buf, buf + n);
        while (rx.size() >= 6) {
          if (rx[0] != 0xFF || rx[1] != 0xFF) {
            rx.erase(rx.begin());
            continue;
          }
          const uint8_t pkt_len = rx[3];
          const std::size_t total = static_cast<std::size_t>(pkt_len) + 4;
          if (rx.size() < total) {
            break;
          }
          const uint8_t id = rx[2];
          const uint8_t inst = rx[4];
          if (inst == 0x02 && rx.size() >= 8) {
            // Respond with fixed tick 2300 for all servos
            const uint16_t tick = 2300;
            std::vector<uint8_t> resp{
              0xFF, 0xFF, id, 0x04, 0x00,
              static_cast<uint8_t>(tick & 0xFF),
              static_cast<uint8_t>((tick >> 8) & 0xFF),
              0x00};
            resp.back() = st3215::checksum(&resp[2], resp.size() - 3);
            (void)::write(master_fd, resp.data(), resp.size());
          } else if (inst == 0x83 && total >= 16) {
            saw_sync_write.store(true);
            last_cmd_id1.store(
              static_cast<uint16_t>(rx[8]) | (static_cast<uint16_t>(rx[9]) << 8));
          }
          rx.erase(rx.begin(), rx.begin() + static_cast<std::ptrdiff_t>(total));
        }
      } else {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    }
  });
  struct JoinGuard {
    std::atomic<bool> & run;
    std::thread & t;
    ~JoinGuard() { run.store(false); if (t.joinable()) { t.join(); } }
  } guard{running, sim_bus};

  St3215SteeringHardware hw;
  hardware_interface::HardwareComponentParams params;
  params.hardware_info = make_steering_hw_info(yaml_path);
  params.logger = rclcpp::get_logger("test_st3215");
  params.clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);

  ASSERT_EQ(hw.init(params), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(
    hw.on_configure(rclcpp_lifecycle::State{}),
    hardware_interface::CallbackReturn::SUCCESS);
  (void)hw.on_export_state_interfaces();
  (void)hw.on_export_command_interfaces();
  ASSERT_EQ(
    hw.on_activate(rclcpp_lifecycle::State{}),
    hardware_interface::CallbackReturn::SUCCESS);

  EXPECT_NEAR(
    hw.get_state("front_steer_joint_left/position"),
    st3215::ticks_to_rad(2300, 2048, 1),
    1e-4);

  hw.set_command("front_steer_joint_left/position", 0.4);
  ASSERT_EQ(
    hw.write(rclcpp::Time(0, 0), rclcpp::Duration::from_seconds(0.01)),
    hardware_interface::return_type::OK);

  for (int i = 0; i < 20 && !saw_sync_write.load(); ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  EXPECT_TRUE(saw_sync_write.load());
  EXPECT_EQ(last_cmd_id1.load(), st3215::rad_to_ticks(0.4, 2048, 1));

  ASSERT_EQ(
    hw.read(rclcpp::Time(0, 0), rclcpp::Duration::from_seconds(0.01)),
    hardware_interface::return_type::OK);

  EXPECT_EQ(
    hw.on_deactivate(rclcpp_lifecycle::State{}),
    hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(
    hw.on_cleanup(rclcpp_lifecycle::State{}),
    hardware_interface::CallbackReturn::SUCCESS);

  running.store(false);
  sim_bus.join();
  ::close(slave_fd);
  ::close(master_fd);
  std::remove(yaml_path.c_str());
}

}  // namespace
}  // namespace rocker_bogie_hardware

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
