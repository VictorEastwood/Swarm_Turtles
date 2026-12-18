#pragma once

#include <mavlink/v2.0/common/mavlink.h>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <optional>

#include <cstddef>
#include <cstdint>
#include <array>
#include <functional>

namespace micovio_driver
{
using VehicleOdometry = px4_msgs::msg::VehicleOdometry;

// Per-instance storage: chunks and serial timeouts never reset an incomplete frame.
class Decoder
{
public:
  using Callback = std::function<void(const mavlink_message_t &)>;
  void feed(const uint8_t * bytes, std::size_t size, const Callback & callback);
  void reset();
  uint64_t valid_frames() const {return valid_frames_;}
  uint64_t invalid_frames() const {return invalid_frames_;}

private:
  mavlink_message_t buffer_{};
  mavlink_status_t status_{};
  uint64_t valid_frames_{};
  uint64_t invalid_frames_{};
};

// PX4-style frame/variance mapping. Timestamp uses host monotonic receipt time.
VehicleOdometry convert_odometry(const mavlink_odometry_t & input, uint64_t receipt_us);
std::optional<nav_msgs::msg::Odometry> ros_odometry(const mavlink_odometry_t & input);
}  // namespace micovio_driver
