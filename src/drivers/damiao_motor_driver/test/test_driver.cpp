#include "damiao_motor_driver/damiao_driver_node.hpp"

#include <gtest/gtest.h>
#include <linux/can/error.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace damiao_motor_driver
{
using namespace std::chrono_literals;
using Params = std::vector<rclcpp::Parameter>;

static std::unordered_map<std::string, int> peers;

// Same send/receive code and worker threads as production, no CAN hardware.
int SocketCan::open_device(const CanChannel & channel, std::string &)
{
  int pair[2];
  if (::socketpair(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK, 0, pair) != 0) {
    return -1;
  }
  peers.emplace(channel.name, pair[1]);
  return pair[0];
}

class DriverTest : public ::testing::Test
{
protected:
  using Node = DamiaoDriverNode;
  std::shared_ptr<Node> node;

  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void TearDown() override
  {
    node.reset();
    for (const auto & peer : peers) {
      ::close(peer.second);
    }
    peers.clear();
  }

  Params mixed()
  {
    return {
      {"can_interfaces", std::vector<std::string>{"a", "b"}},
      {"can_config.b.mode", "CANFD"}, {"can_config.b.dbitrate", 5000000},
      {"can_config.b.brs", true}, {"motors", std::vector<std::string>{"m1", "m2"}},
      {"motor_config.m1.motor_type", "DM2325"}, {"motor_config.m1.channel", "a"},
      {"motor_config.m1.can_id", 1}, {"motor_config.m1.master_id", 17},
      {"motor_config.m2.motor_type", "DM2325"}, {"motor_config.m2.channel", "b"},
      {"motor_config.m2.can_id", 2}, {"motor_config.m2.master_id", 17},
      {"motor_config.m2.control_mode", "VELOCITY"}, {"parameter_timeout_ms", 500}};
  }

  void start(const Params & params)
  {
    node = std::make_shared<Node>(rclcpp::NodeOptions().parameter_overrides(params));
  }

  bool enable(int id)
  {
    std::string message;
    return node->send_special_command(id, 0xfc, message);
  }

  void velocity()
  {
    auto msg = std::make_shared<Node::MotorCommand>();
    msg->can_id = 2;
    msg->control_mode = msg->MODE_VELOCITY;
    msg->velocity = 1.0;
    node->handle_command(msg);
  }

  auto read_register()
  {
    auto req = std::make_shared<Node::ReadMotorParameter::Request>();
    auto res = std::make_shared<Node::ReadMotorParameter::Response>();
    req->can_id = 2;
    req->register_id = 7;
    node->handle_read_parameter(req, res);
    return res;
  }

  void watchdog() {node->enforce_command_timeouts();}
  bool fault() {return node->fault_.load();}

  bool feedback(int id)
  {
    std::lock_guard<std::mutex> lock(node->motors_mutex_);
    return node->motors_.at(id).has_feedback;
  }

  canfd_frame receive(const std::string & bus, int mtu)
  {
    pollfd fd{peers.at(bus), POLLIN, 0};
    canfd_frame frame{};
    EXPECT_EQ(::poll(&fd, 1, 500), 1);
    EXPECT_EQ(::read(fd.fd, &frame, sizeof(frame)), mtu);
    return frame;
  }

  template<typename F>
  bool wait_for(F done)
  {
    for (int i = 0; i < 200 && !done(); ++i) {
      std::this_thread::sleep_for(2ms);
    }
    return done();
  }
};

TEST_F(DriverTest, MixedRoutingAndTimeout)
{
  start(mixed());
  ASSERT_TRUE(enable(1));
  ASSERT_TRUE(enable(2));
  EXPECT_EQ(receive("a", CAN_MTU).data[7], 0xfc);
  auto frame = receive("b", CANFD_MTU);
  EXPECT_EQ(frame.can_id, 0x202U);
  EXPECT_EQ(frame.flags, CANFD_BRS);
  velocity();
  EXPECT_EQ(receive("b", CANFD_MTU).len, 4);
  std::this_thread::sleep_for(120ms);
  watchdog();
  EXPECT_EQ(receive("b", CANFD_MTU).data[7], 0xfd);
  node.reset();
  EXPECT_EQ(receive("a", CAN_MTU).data[7], 0xfd);
}

TEST_F(DriverTest, FeedbackAndRegisterIsolation)
{
  start(mixed());
  canfd_frame frame{};
  frame.can_id = 17;
  frame.len = 8;
  frame.data[0] = 0x12;
  ASSERT_EQ(::write(peers.at("a"), &frame, CAN_MTU), CAN_MTU);
  frame.len = 12;
  ASSERT_EQ(::write(peers.at("b"), &frame, CANFD_MTU), CANFD_MTU);
  frame.len = 8;
  frame.data[0] = 0x11;
  ASSERT_EQ(::write(peers.at("a"), &frame, CAN_MTU), CAN_MTU);
  ASSERT_TRUE(wait_for([this]() {return feedback(1);}));
  EXPECT_FALSE(feedback(2));
  frame.data[0] = 0x12;
  ASSERT_EQ(::write(peers.at("b"), &frame, CANFD_MTU), CANFD_MTU);
  ASSERT_TRUE(wait_for([this]() {return feedback(2);}));

  auto pending = std::async(std::launch::async, [this]() {return read_register();});
  EXPECT_EQ(receive("b", CANFD_MTU).can_id, 0x7ffU);
  frame.data[0] = 2;
  frame.data[2] = 0x33;
  frame.data[3] = 7;
  frame.data[4] = 41;
  ASSERT_EQ(::write(peers.at("a"), &frame, CAN_MTU), CAN_MTU);
  EXPECT_EQ(pending.wait_for(30ms), std::future_status::timeout);
  frame.data[4] = 42;
  ASSERT_EQ(::write(peers.at("b"), &frame, CANFD_MTU), CANFD_MTU);
  auto result = pending.get();
  EXPECT_TRUE(result->success);
  EXPECT_EQ(result->uint_value, 42U);
}

TEST_F(DriverTest, BusOffInhibitsBothChannels)
{
  start(mixed());
  ASSERT_TRUE(enable(1));
  receive("a", CAN_MTU);
  can_frame error{};
  error.can_id = CAN_ERR_FLAG | CAN_ERR_BUSOFF;
  ASSERT_EQ(::write(peers.at("b"), &error, CAN_MTU), CAN_MTU);
  ASSERT_TRUE(wait_for([this]() {return fault();}));
  watchdog();
  EXPECT_EQ(receive("a", CAN_MTU).data[7], 0xfd);
  EXPECT_FALSE(enable(1));
  EXPECT_FALSE(enable(2));
}

TEST_F(DriverTest, TwoFdChannelsWithIndependentBrs)
{
  auto params = mixed();
  params.emplace_back("can_config.a.mode", "CANFD");
  params.emplace_back("can_config.a.dbitrate", 2000000);
  start(params);
  ASSERT_TRUE(enable(1));
  ASSERT_TRUE(enable(2));
  EXPECT_EQ(receive("a", CANFD_MTU).flags, 0);
  EXPECT_EQ(receive("b", CANFD_MTU).flags, CANFD_BRS);
}

TEST_F(DriverTest, TwoClassicChannels)
{
  auto params = mixed();
  params.at(1) = rclcpp::Parameter("can_config.b.mode", "CAN");
  start(params);
  ASSERT_TRUE(enable(1));
  ASSERT_TRUE(enable(2));
  EXPECT_EQ(receive("a", CAN_MTU).can_id, 1U);
  EXPECT_EQ(receive("b", CAN_MTU).can_id, 0x202U);
}

TEST_F(DriverTest, ClassicFramesOnFdLink)
{
  auto params = mixed();
  params.emplace_back("can_config.b.tx_frame", "CAN");
  start(params);
  ASSERT_TRUE(enable(2));
  EXPECT_EQ(receive("b", CAN_MTU).data[7], 0xfc);
}

TEST_F(DriverTest, LegacySingleInterface)
{
  start(
    {{"can_interface", "old"}, {"motors", std::vector<std::string>{"m"}},
      {"motor_config.m.motor_type", "DM2325"}, {"motor_config.m.can_id", 1},
      {"motor_config.m.master_id", 17}});
  ASSERT_TRUE(enable(1));
  EXPECT_EQ(receive("old", CAN_MTU).can_id, 1U);
}

TEST_F(DriverTest, InvalidConfigurationBeforeOpening)
{
  auto params = mixed();
  params.emplace_back("can_interface_override", "single");
  EXPECT_THROW(start(params), std::invalid_argument);
  EXPECT_THROW(start({{"can_config.can0.mode", "CANFD"}}), std::invalid_argument);
  EXPECT_THROW(start({{"can_config.can0.tx_frame", "CANFD"}}), std::invalid_argument);
  EXPECT_TRUE(peers.empty());
}

}  // namespace damiao_motor_driver
