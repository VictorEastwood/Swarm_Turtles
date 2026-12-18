#include "micovio_driver/decoder.hpp"
#include "micovio_driver/serial_port.hpp"
#include <gtest/gtest.h>
#include <poll.h>
#include <pty.h>
#include <unistd.h>

#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace
{
mavlink_odometry_t sample()
{
  mavlink_odometry_t value{};
  value.time_usec = 12345678;
  value.frame_id = MAV_FRAME_LOCAL_FRD;
  value.child_frame_id = MAV_FRAME_BODY_FRD;
  value.estimator_type = MAV_ESTIMATOR_TYPE_VIO;
  value.x = 1.25F; value.y = -2.0F; value.z = -0.5F;
  value.q[0] = 1.0F;
  value.vx = 0.5F; value.vy = 0.25F; value.vz = -0.1F;
  for (int i = 0; i < 21; ++i) {
    value.pose_covariance[i] = static_cast<float>(i + 1);
    value.velocity_covariance[i] = static_cast<float>(i + 101);
  }
  value.reset_counter = 3;
  value.quality = 85;
  return value;
}

std::vector<uint8_t> encode(const mavlink_odometry_t & value)
{
  mavlink_message_t message{};
  mavlink_msg_odometry_encode(42, 197, &message, &value);
  std::vector<uint8_t> bytes(MAVLINK_MAX_PACKET_LEN);
  bytes.resize(mavlink_msg_to_send_buffer(bytes.data(), &message));
  return bytes;
}
}  // namespace

TEST(Decoder, EveryPossibleSplitAndBytewise)
{
  const auto packet = encode(sample());
  for (std::size_t split = 0; split <= packet.size(); ++split) {
    micovio_driver::Decoder decoder;
    int received = 0;
    const auto callback = [&](const mavlink_message_t & message) {
      EXPECT_EQ(message.msgid, MAVLINK_MSG_ID_ODOMETRY);
      EXPECT_EQ(message.sysid, 42);
      mavlink_odometry_t decoded{};
      mavlink_msg_odometry_decode(&message, &decoded);
      EXPECT_FLOAT_EQ(decoded.x, 1.25F);
      EXPECT_EQ(decoded.time_usec, 12345678U);
      ++received;
    };
    decoder.feed(packet.data(), split, callback);
    decoder.feed(nullptr, 0, callback);  // Empty read/timeout preserves state.
    decoder.feed(packet.data() + split, packet.size() - split, callback);
    EXPECT_EQ(received, 1) << "split=" << split;
  }
  micovio_driver::Decoder decoder;
  int received = 0;
  for (const auto byte : packet) {
    decoder.feed(&byte, 1, [&](const mavlink_message_t &) {++received;});
  }
  EXPECT_EQ(received, 1);
}

TEST(Decoder, BurstNoiseCorruptCrcAndIndependentInstances)
{
  const auto packet = encode(sample());
  auto corrupt = packet;
  corrupt[20] ^= 1;  // Alter payload without updating CRC.
  std::vector<uint8_t> stream{0, 1, 2, 3, 0};
  stream.insert(stream.end(), corrupt.begin(), corrupt.end());
  for (int i = 0; i < 100; ++i) {stream.insert(stream.end(), packet.begin(), packet.end());}
  micovio_driver::Decoder first, second;
  int received = 0, independent = 0;
  first.feed(packet.data(), 17, [&](const mavlink_message_t &) {++independent;});
  second.feed(stream.data(), stream.size(), [&](const mavlink_message_t &) {++received;});
  EXPECT_EQ(received, 100);
  EXPECT_EQ(second.invalid_frames(), 1U);
  EXPECT_EQ(second.valid_frames(), 100U);
  first.feed(packet.data() + 17, packet.size() - 17,
    [&](const mavlink_message_t &) {++independent;});
  EXPECT_EQ(independent, 1);
}

TEST(Conversion, FrameVarianceQualityAndReceiptTime)
{
  auto input = sample();
  const auto output = micovio_driver::convert_odometry(input, 998877);
  EXPECT_EQ(output.pose_frame, output.POSE_FRAME_FRD);
  EXPECT_EQ(output.velocity_frame, output.VELOCITY_FRAME_BODY_FRD);
  EXPECT_EQ(output.timestamp, 998877U);
  EXPECT_EQ(output.timestamp_sample, 998877U);
  EXPECT_FLOAT_EQ(output.position[0], input.x);
  EXPECT_FLOAT_EQ(output.q[0], 1.0F);
  EXPECT_FLOAT_EQ(output.position_variance[1], 7.0F);
  EXPECT_FLOAT_EQ(output.orientation_variance[2], 21.0F);
  EXPECT_FLOAT_EQ(output.velocity_variance[2], 112.0F);
  EXPECT_EQ(output.reset_counter, 3);
  EXPECT_EQ(output.quality, 85);
  input.frame_id = MAV_FRAME_LOCAL_ENU;
  input.child_frame_id = MAV_FRAME_LOCAL_ENU;
  const auto enu = micovio_driver::convert_odometry(input, 0);
  EXPECT_EQ(enu.pose_frame, enu.POSE_FRAME_NED);
  EXPECT_FLOAT_EQ(enu.position[0], input.y);
  EXPECT_FLOAT_EQ(enu.position[2], -input.z);
  EXPECT_FLOAT_EQ(enu.velocity[0], input.vy);
  EXPECT_FLOAT_EQ(enu.position_variance[0], 7.0F);
  EXPECT_FLOAT_EQ(enu.velocity_variance[0], 107.0F);
}

TEST(Conversion, UnknownFieldsStayUnknown)
{
  auto input = sample();
  input.frame_id = MAV_FRAME_GLOBAL;
  input.child_frame_id = MAV_FRAME_GLOBAL;
  input.pose_covariance[0] = std::numeric_limits<float>::quiet_NaN();
  input.velocity_covariance[0] = std::numeric_limits<float>::quiet_NaN();
  const auto output = micovio_driver::convert_odometry(input, 1);
  EXPECT_EQ(output.pose_frame, output.POSE_FRAME_UNKNOWN);
  EXPECT_EQ(output.velocity_frame, output.VELOCITY_FRAME_UNKNOWN);
  EXPECT_TRUE(std::isnan(output.position[0]));
  EXPECT_TRUE(std::isnan(output.velocity[0]));
  EXPECT_TRUE(std::isnan(output.orientation_variance[2]));
  input = sample();
  input.estimator_type = MAV_ESTIMATOR_TYPE_NAIVE;
  const auto naive = micovio_driver::convert_odometry(input, 1);
  EXPECT_TRUE(std::isnan(naive.position_variance[0]));
  EXPECT_TRUE(std::isnan(naive.velocity_variance[0]));
}

TEST(Serial, PseudoTerminalFragmentedAndConcatenatedFrames)
{
  int master = -1, slave = -1;
  std::array<char, 128> path{};
  ASSERT_EQ(openpty(&master, &slave, path.data(), nullptr, nullptr), 0);
  micovio_driver::SerialPort serial;
  ASSERT_NO_THROW(serial.open(path.data(), 921600));
  ::close(slave);
  const auto packet = encode(sample());
  micovio_driver::Decoder decoder;
  int received = 0;
  const auto callback = [&](const mavlink_message_t &) {++received;};
  auto drain = [&]() {
      pollfd descriptor{serial.fd(), POLLIN, 0};
      EXPECT_GT(::poll(&descriptor, 1, 1000), 0);
      std::array<uint8_t, 31> buffer{};  // Force frames across many actual reads.
      while (true) {
        const auto count = ::read(serial.fd(), buffer.data(), buffer.size());
        if (count <= 0) {break;}
        decoder.feed(buffer.data(), static_cast<std::size_t>(count), callback);
      }
    };
  ASSERT_EQ(::write(master, packet.data(), 13), 13);
  drain();
  EXPECT_EQ(received, 0);
  pollfd descriptor{serial.fd(), POLLIN, 0};
  EXPECT_EQ(::poll(&descriptor, 1, 20), 0);  // Timeout between fragments.
  std::vector<uint8_t> rest(packet.begin() + 13, packet.end());
  rest.insert(rest.end(), packet.begin(), packet.end());
  ASSERT_EQ(::write(master, rest.data(), rest.size()), static_cast<ssize_t>(rest.size()));
  drain();
  EXPECT_EQ(received, 2);
  serial.close();
  ::close(master);
}

TEST(RosOdometry, FrdBodyAndCovariance)
{
  auto in = sample();
  in.q[0] = in.q[3] = 1.0F;
  in.yawspeed = 0.25F;
  const auto out = micovio_driver::ros_odometry(in);
  ASSERT_TRUE(out);
  EXPECT_EQ(out->header.frame_id, "odom");
  EXPECT_EQ(out->child_frame_id, "base_link");
  EXPECT_DOUBLE_EQ(out->pose.pose.position.x, 1.25);
  EXPECT_DOUBLE_EQ(out->pose.pose.position.y, 2.0);
  EXPECT_DOUBLE_EQ(out->pose.pose.position.z, 0.5);
  EXPECT_NEAR(out->pose.pose.orientation.z, -std::sqrt(0.5), 1e-10);
  EXPECT_NEAR(out->pose.pose.orientation.w, std::sqrt(0.5), 1e-10);
  EXPECT_DOUBLE_EQ(out->twist.twist.linear.y, -0.25);
  EXPECT_DOUBLE_EQ(out->twist.twist.angular.z, -0.25);
  EXPECT_DOUBLE_EQ(out->pose.covariance[1], -2.0);
  EXPECT_DOUBLE_EQ(out->pose.covariance[6], -2.0);
  EXPECT_DOUBLE_EQ(out->twist.covariance[35], 121.0);
}

TEST(RosOdometry, NedToEnuAndLocalVelocity)
{
  auto in = sample();
  in.frame_id = in.child_frame_id = MAV_FRAME_LOCAL_NED;
  const auto out = micovio_driver::ros_odometry(in);
  ASSERT_TRUE(out);
  EXPECT_DOUBLE_EQ(out->pose.pose.position.x, -2.0);
  EXPECT_DOUBLE_EQ(out->pose.pose.position.y, 1.25);
  EXPECT_NEAR(out->pose.pose.orientation.z, std::sqrt(0.5), 1e-10);
  EXPECT_DOUBLE_EQ(out->twist.twist.linear.x, 0.5);
  EXPECT_DOUBLE_EQ(out->twist.twist.linear.y, -0.25);
  EXPECT_DOUBLE_EQ(out->pose.covariance[0], 7.0);
  in.q[3] = 1.0F;
  const auto east = micovio_driver::ros_odometry(in);
  ASSERT_TRUE(east);
  EXPECT_NEAR(east->twist.twist.linear.x, 0.25, 1e-10);
  EXPECT_NEAR(east->twist.twist.linear.y, 0.5, 1e-10);
}

TEST(RosOdometry, InvalidSamples)
{
  auto in = sample();
  in.child_frame_id = MAV_FRAME_GLOBAL;
  auto out = micovio_driver::ros_odometry(in);
  ASSERT_TRUE(out);
  EXPECT_TRUE(std::isnan(out->twist.twist.linear.x));
  in.quality = -1;
  EXPECT_FALSE(micovio_driver::ros_odometry(in));
  in.quality = 0;
  in.q[0] = 0;
  EXPECT_FALSE(micovio_driver::ros_odometry(in));
  in.q[0] = 1;
  in.x = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(micovio_driver::ros_odometry(in));
}
