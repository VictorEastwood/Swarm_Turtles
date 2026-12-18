#include "micovio_driver/decoder.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace micovio_driver
{
void Decoder::feed(const uint8_t * bytes, std::size_t size, const Callback & callback)
{
  for (std::size_t i = 0; i < size; ++i) {
    mavlink_message_t message{};
    mavlink_status_t report{};
    const auto result = mavlink_frame_char_buffer(
      &buffer_, &status_, bytes[i], &message, &report);
    if (result == MAVLINK_FRAMING_OK) {
      ++valid_frames_;
      callback(message);
    } else if (result == MAVLINK_FRAMING_BAD_CRC || result == MAVLINK_FRAMING_BAD_SIGNATURE) {
      ++invalid_frames_;
      // Same resynchronization rule as the official mavlink_parse_char helper.
      status_.parse_state = MAVLINK_PARSE_STATE_IDLE;
      if (bytes[i] == MAVLINK_STX || bytes[i] == MAVLINK_STX_MAVLINK1) {
        mavlink_frame_char_buffer(&buffer_, &status_, bytes[i], &message, &report);
      }
    }
  }
}

void Decoder::reset()
{
  buffer_ = {};
  status_ = {};
}

namespace
{
bool finite3(float x, float y, float z)
{
  return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
}

// Return frame type, converting local ENU/FLU vectors to NED/FRD as PX4 does.
uint8_t local_vector(uint8_t frame, float x, float y, float z, std::array<float, 3> & out)
{
  if (!finite3(x, y, z)) {return VehicleOdometry::POSE_FRAME_UNKNOWN;}
  switch (frame) {
    case MAV_FRAME_LOCAL_NED:
      out = {x, y, z}; return VehicleOdometry::POSE_FRAME_NED;
    case MAV_FRAME_LOCAL_ENU:
      out = {y, x, -z}; return VehicleOdometry::POSE_FRAME_NED;
    case MAV_FRAME_LOCAL_FRD:
      out = {x, y, z}; return VehicleOdometry::POSE_FRAME_FRD;
    case MAV_FRAME_LOCAL_FLU:
      out = {x, -y, -z}; return VehicleOdometry::POSE_FRAME_FRD;
    default:
      return VehicleOdometry::POSE_FRAME_UNKNOWN;
  }
}

void vector_variance(const float * covariance, uint8_t frame, std::array<float, 3> & out)
{
  // MAVLink uses NaN in the first element to indicate the entire covariance is unknown.
  if (!std::isfinite(covariance[0])) {return;}
  if (frame == MAV_FRAME_LOCAL_ENU) {
    out = {covariance[6], covariance[0], covariance[11]};
  } else {
    out = {covariance[0], covariance[6], covariance[11]};
  }
}
}  // namespace

VehicleOdometry convert_odometry(const mavlink_odometry_t & in, uint64_t receipt_us)
{
  VehicleOdometry out;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  out.position.fill(nan); out.q.fill(nan); out.velocity.fill(nan);
  out.angular_velocity.fill(nan); out.position_variance.fill(nan);
  out.orientation_variance.fill(nan); out.velocity_variance.fill(nan);
  out.timestamp = receipt_us;
  out.timestamp_sample = receipt_us;
  out.pose_frame = local_vector(in.frame_id, in.x, in.y, in.z, out.position);
  if (out.pose_frame != VehicleOdometry::POSE_FRAME_UNKNOWN &&
    in.estimator_type != MAV_ESTIMATOR_TYPE_NAIVE)
  {
    vector_variance(in.pose_covariance, in.frame_id, out.position_variance);
  }

  // Matches PX4's MAVLink receiver: quaternion copied as w,x,y,z.
  // Its ENU/FLU orientation-covariance caveat also applies; see README.
  if (std::all_of(in.q, in.q + 4, [](float value) {return std::isfinite(value);})) {
    std::copy(in.q, in.q + 4, out.q.begin());
    if (in.estimator_type != MAV_ESTIMATOR_TYPE_NAIVE && std::isfinite(in.pose_covariance[0])) {
      out.orientation_variance = {
        in.pose_covariance[15], in.pose_covariance[18], in.pose_covariance[20]};
    }
  }

  const auto velocity_local_frame = local_vector(
    in.child_frame_id, in.vx, in.vy, in.vz, out.velocity);
  if (velocity_local_frame == VehicleOdometry::POSE_FRAME_NED) {
    out.velocity_frame = VehicleOdometry::VELOCITY_FRAME_NED;
  } else if (velocity_local_frame == VehicleOdometry::POSE_FRAME_FRD) {
    out.velocity_frame = VehicleOdometry::VELOCITY_FRAME_FRD;
  } else if ((in.child_frame_id == MAV_FRAME_BODY_FRD ||
    in.child_frame_id == MAV_FRAME_BODY_NED || in.child_frame_id == MAV_FRAME_BODY_OFFSET_NED) &&
    finite3(in.vx, in.vy, in.vz))
  {
    out.velocity_frame = VehicleOdometry::VELOCITY_FRAME_BODY_FRD;
    out.velocity = {in.vx, in.vy, in.vz};
  }
  if (out.velocity_frame != VehicleOdometry::VELOCITY_FRAME_UNKNOWN &&
    in.estimator_type != MAV_ESTIMATOR_TYPE_NAIVE)
  {
    vector_variance(in.velocity_covariance, in.child_frame_id, out.velocity_variance);
  }
  if (finite3(in.rollspeed, in.pitchspeed, in.yawspeed)) {
    out.angular_velocity = {in.rollspeed, in.pitchspeed, in.yawspeed};
  }
  out.reset_counter = in.reset_counter;
  out.quality = in.quality;
  return out;
}
}  // namespace micovio_driver
