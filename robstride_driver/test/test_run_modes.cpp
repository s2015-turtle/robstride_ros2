#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <thread>
#include <utility>

#include <rclcpp/rclcpp.hpp>

#include "robstride_driver/driver.hpp"
#include "robstride_driver/motor_profile.hpp"

namespace rs = robstride_driver;
using namespace std::chrono_literals;

namespace
{
using Message = can_msgs::msg::Frame;

// A local topic peer, independent of SocketCAN and any physical bridge.
class RunModes : public ::testing::Test
{
protected:
  void SetUp() override
  {
    context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    auto & options = config.settings.transport;
    options.node_name = "mode_test_driver";
    options.transmit_topic = "/robstride_test_modes/tx";
    options.receive_topic = "/robstride_test_modes/rx";
    options.context = context;
    config.settings.startup_confirmation_timeout = 1s;
    config.settings.stop_interval = 0ms;
    config.settings.stop_repetitions = 1;
    peer = std::make_shared<rclcpp::Node>("mode_test_peer", rclcpp::NodeOptions().context(context));
    publisher = peer->create_publisher<Message>(options.receive_topic, 64);
    subscription = peer->create_subscription<Message>(
      options.transmit_topic, 64, [this](Message::ConstSharedPtr msg) {respond(*msg);});
    rclcpp::ExecutorOptions exec_options;
    exec_options.context = context;
    executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(exec_options);
    executor->add_node(peer);
    worker = std::thread([this]() {
        while (!finished) {executor->spin_once(10ms);}
      });
  }

  void TearDown() override
  {
    finished = true;
    if (worker.joinable()) {worker.join();}
    context->shutdown("run mode test complete");
  }

  void add(rs::RunMode mode)
  {
    rs::JointData joint;
    joint.run_mode = mode;
    joint.can_id = config.joints.size() + 1;
    joint.name = "joint_" + std::to_string(joint.can_id);
    joint.limits = rs::motor_profile("EL05");
    joint.command_limits = {-50, 50, -5, 5, -1, 1};
    joint.can_timeout_ticks = 4000;
    joint.current_limit = 2;
    joint.speed_limit = 4;
    joint.acceleration = 10;
    config.joints.push_back(joint);
  }

  void respond(const Message & msg)
  {
    const uint8_t id = msg.id & 0xff;
    const auto type = msg.id >> 24;
    const uint16_t index = msg.data[0] | (msg.data[1] << 8);
    Message reply;
    reply.is_extended = true;
    reply.dlc = 8;
    if (type == rs::kTypeReadParameter) {
      reply.id = 0x110000fdu | (id << 8);
      reply.data = registers[{id, index}];
      if (index == rs::kIndexMechPos) {
        reply.data = rs::make_write_float(id, 0xfd, index, positions[id]).data;
      }
    } else {
      if (type == rs::kTypeWriteParameter) {
        registers[{id, index}] = msg.data;
        if (enabled[id] && index == rs::kIndexLocRef) {
          EXPECT_NE(msg.data, rs::make_write_float(id, 0xfd, index, 0).data);
          if (msg.data == rs::make_write_float(id, 0xfd, index, 22).data) {positions[id] = 22;}
        }
      } else if (type == rs::kTypeEnable) {
        enabled[id] = true;
        ++enables;
      } else if (type == rs::kTypeStop) {
        enabled[id] = false;
      } else if (type == rs::kTypeMotionControl) {
        EXPECT_EQ(id, 5);
      }
      reply.id = 0x020000fdu | (id << 8) | (enabled[id] ? 0x800000u : 0u);
    }
    publisher->publish(reply);
  }

  rs::DriverConfiguration config;
  std::atomic<int> enables{0};
  std::map<uint8_t, float> positions{{1, 20}, {2, 20}};
  std::map<uint8_t, bool> enabled;
  std::map<std::pair<uint8_t, uint16_t>, std::array<uint8_t, 8>> registers;
  rclcpp::Context::SharedPtr context;
  rclcpp::Node::SharedPtr peer;
  rclcpp::Publisher<Message>::SharedPtr publisher;
  rclcpp::Subscription<Message>::SharedPtr subscription;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  std::atomic<bool> finished{false};
  std::thread worker;
};

TEST_F(RunModes, MixedActivationCommandsReadbackAndStop)
{
  add(rs::RunMode::Csp);
  add(rs::RunMode::Pp);
  add(rs::RunMode::Velocity);
  add(rs::RunMode::Current);
  add(rs::RunMode::Mit);
  rs::RobStrideDriver driver(rclcpp::get_logger("mixed"));
  ASSERT_TRUE(driver.initialize(config));
  ASSERT_TRUE(driver.open());
  ASSERT_TRUE(driver.start());
  ASSERT_EQ(enables, 5);
  ASSERT_TRUE(driver.update_state());
  EXPECT_DOUBLE_EQ(driver.joints()[0].state.position, 20);
  EXPECT_DOUBLE_EQ(driver.joints()[1].state.position, 20);
  ASSERT_TRUE(driver.apply_command_modes(
      {{true}, {true}, {false, true}, {false, false, false, true}, {}}));
  driver.joints()[0].command.position = 22;
  driver.joints()[2].command.velocity = 3;
  driver.joints()[3].command.current = 1;
  ASSERT_TRUE(driver.send_commands());
  const auto deadline = std::chrono::steady_clock::now() + 1s;
  while (driver.joints()[0].state.position != 22 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(5ms);
    ASSERT_TRUE(driver.update_state());
  }
  EXPECT_DOUBLE_EQ(driver.joints()[0].state.position, 22);
  EXPECT_DOUBLE_EQ(driver.joints()[1].state.position, 20);
  driver.stop();
  driver.close();
  finished = true;
  worker.join();
  EXPECT_EQ((registers[{3, rs::kIndexSpdRef}]), rs::make_write_float(3, 0xfd, 0x700a, 3).data);
  EXPECT_EQ((registers[{4, rs::kIndexIqRef}]), rs::make_write_float(4, 0xfd, 0x7006, 1).data);
  EXPECT_EQ((registers[{2, rs::kIndexVelMax}]), rs::make_write_float(2, 0xfd, 0x7024, 4).data);
  EXPECT_EQ((registers[{2, rs::kIndexAccSet}]), rs::make_write_float(2, 0xfd, 0x7025, 10).data);
  for (const auto & motor : enabled) {EXPECT_FALSE(motor.second);}
}

TEST_F(RunModes, RejectsOutOfRangePositionBeforeEnable)
{
  add(rs::RunMode::Csp);
  config.joints.front().command_limits.position_max = 10;
  rs::RobStrideDriver driver(rclcpp::get_logger("invalid_position"));
  ASSERT_TRUE(driver.initialize(config));
  ASSERT_TRUE(driver.open());
  EXPECT_FALSE(driver.start());
  EXPECT_EQ(enables, 0);
}
}  // namespace
