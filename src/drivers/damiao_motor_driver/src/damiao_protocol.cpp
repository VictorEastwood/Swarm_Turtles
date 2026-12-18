#include "damiao_motor_driver/damiao_protocol.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <unordered_map>

namespace damiao_motor_driver
{
namespace
{

constexpr uint16_t kStandardCanIdMax = 0x7ff;
constexpr uint16_t kPositionVelocityOffset = 0x100;
constexpr uint16_t kVelocityOffset = 0x200;

void validate_can_id(uint16_t can_id)
{
  if (can_id > kStandardCanIdMax) {
    throw std::invalid_argument("CAN ID exceeds the 11-bit standard frame range");
  }
}

uint16_t float_to_uint(float value, float minimum, float maximum, uint8_t bits)
{
  if (!std::isfinite(value) || !std::isfinite(minimum) || !std::isfinite(maximum) ||
    maximum <= minimum)
  {
    throw std::invalid_argument("invalid floating-point value or mapping range");
  }
  const float clamped = std::clamp(value, minimum, maximum);
  const auto integer_max = static_cast<uint32_t>((1U << bits) - 1U);
  const float normalized = (clamped - minimum) / (maximum - minimum);
  return static_cast<uint16_t>(std::lround(normalized * static_cast<float>(integer_max)));
}

float uint_to_float(uint16_t value, float minimum, float maximum, uint8_t bits)
{
  const auto integer_max = static_cast<float>((1U << bits) - 1U);
  return static_cast<float>(value) * (maximum - minimum) / integer_max + minimum;
}

template<typename T>
void copy_little_endian(std::array<uint8_t, 8> & data, std::size_t offset, T value)
{
  static_assert(std::numeric_limits<float>::is_iec559, "IEEE-754 float is required");
  static_assert(sizeof(T) == 4, "Only four-byte values are supported");
  std::memcpy(data.data() + offset, &value, sizeof(T));
}

can_frame make_frame(uint16_t can_id, const std::array<uint8_t, 8> & data, uint8_t length)
{
  validate_can_id(can_id);
  can_frame frame{};
  frame.can_id = can_id;
  frame.can_dlc = length;
  std::copy_n(data.begin(), length, frame.data);
  return frame;
}

}  // namespace

std::optional<MotorLimits> limits_for_model(const std::string & model)
{
  // These values are protocol mapping ranges, not physical safety limits.
  static const std::unordered_map<std::string, MotorLimits> limits = {
    {"DM4310", {12.5F, 30.0F, 10.0F}},
    {"DM4310_48V", {12.5F, 50.0F, 10.0F}},
    {"DM4340", {12.5F, 10.0F, 28.0F}},
    {"DM4340_48V", {12.5F, 10.0F, 28.0F}},
    {"DM6006", {12.5F, 45.0F, 12.0F}},
    {"DM8006", {12.5F, 45.0F, 20.0F}},
    {"DM8009", {12.5F, 45.0F, 54.0F}},
    {"DM10010L", {12.5F, 25.0F, 200.0F}},
    {"DM10010", {12.5F, 20.0F, 200.0F}},
    {"DMH3510", {12.5F, 280.0F, 1.0F}},
    {"DMH6215", {12.5F, 45.0F, 10.0F}},
    {"DMG6220", {12.5F, 45.0F, 10.0F}},
    {"DM2325", {12.5F, 200.0F, 10.0F}},
    {"DM3519", {12.5F, 45.0F, 10.0F}},
  };
  const auto it = limits.find(model);
  return it == limits.end() ? std::nullopt : std::optional<MotorLimits>(it->second);
}

std::optional<ControlMode> control_mode_from_string(const std::string & mode)
{
  if (mode == "MIT") {
    return ControlMode::kMit;
  }
  if (mode == "POSITION_VELOCITY" || mode == "POS_VEL") {
    return ControlMode::kPositionVelocity;
  }
  if (mode == "VELOCITY" || mode == "VEL") {
    return ControlMode::kVelocity;
  }
  return std::nullopt;
}

std::string control_mode_to_string(ControlMode mode)
{
  switch (mode) {
    case ControlMode::kMit:
      return "MIT";
    case ControlMode::kPositionVelocity:
      return "POSITION_VELOCITY";
    case ControlMode::kVelocity:
      return "VELOCITY";
  }
  return "UNKNOWN";
}

bool is_uint32_register(uint8_t register_id)
{
  return (register_id >= 7U && register_id <= 10U) ||
         (register_id >= 13U && register_id <= 16U) ||
         (register_id >= 35U && register_id <= 36U);
}

can_frame make_control_command(uint16_t can_id, ControlMode mode, uint8_t command)
{
  uint16_t frame_id = can_id;
  if (mode == ControlMode::kPositionVelocity) {
    frame_id += kPositionVelocityOffset;
  } else if (mode == ControlMode::kVelocity) {
    frame_id += kVelocityOffset;
  }
  std::array<uint8_t, 8> data{};
  data.fill(0xffU);
  data[7] = command;
  return make_frame(frame_id, data, 8U);
}

can_frame make_mit_command(
  uint16_t can_id, const MotorLimits & limits, float position, float velocity,
  float torque, float kp, float kd)
{
  const uint16_t p = float_to_uint(position, -limits.pmax, limits.pmax, 16U);
  const uint16_t v = float_to_uint(velocity, -limits.vmax, limits.vmax, 12U);
  const uint16_t t = float_to_uint(torque, -limits.tmax, limits.tmax, 12U);
  const uint16_t kp_raw = float_to_uint(kp, 0.0F, 500.0F, 12U);
  const uint16_t kd_raw = float_to_uint(kd, 0.0F, 5.0F, 12U);

  std::array<uint8_t, 8> data{};
  data[0] = static_cast<uint8_t>(p >> 8U);
  data[1] = static_cast<uint8_t>(p);
  data[2] = static_cast<uint8_t>(v >> 4U);
  data[3] = static_cast<uint8_t>(((v & 0x0fU) << 4U) | (kp_raw >> 8U));
  data[4] = static_cast<uint8_t>(kp_raw);
  data[5] = static_cast<uint8_t>(kd_raw >> 4U);
  data[6] = static_cast<uint8_t>(((kd_raw & 0x0fU) << 4U) | (t >> 8U));
  data[7] = static_cast<uint8_t>(t);
  return make_frame(can_id, data, 8U);
}

can_frame make_position_velocity_command(uint16_t can_id, float position, float velocity)
{
  if (!std::isfinite(position) || !std::isfinite(velocity)) {
    throw std::invalid_argument("position and velocity must be finite");
  }
  std::array<uint8_t, 8> data{};
  copy_little_endian(data, 0U, position);
  copy_little_endian(data, 4U, velocity);
  return make_frame(can_id + kPositionVelocityOffset, data, 8U);
}

can_frame make_velocity_command(uint16_t can_id, float velocity)
{
  if (!std::isfinite(velocity)) {
    throw std::invalid_argument("velocity must be finite");
  }
  std::array<uint8_t, 8> data{};
  copy_little_endian(data, 0U, velocity);
  return make_frame(can_id + kVelocityOffset, data, 4U);
}

can_frame make_read_parameter_command(uint16_t can_id, uint8_t register_id)
{
  std::array<uint8_t, 8> data{};
  data[0] = static_cast<uint8_t>(can_id & 0xffU);
  data[1] = static_cast<uint8_t>((can_id >> 8U) & 0xffU);
  data[2] = 0x33U;
  data[3] = register_id;
  return make_frame(0x7ffU, data, 8U);
}

std::optional<MotorFeedback> decode_feedback(
  const can_frame & frame, const MotorLimits & limits)
{
  if ((frame.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0U || frame.can_dlc < 8U) {
    return std::nullopt;
  }
  const uint16_t p = static_cast<uint16_t>(frame.data[1] << 8U) | frame.data[2];
  const uint16_t v = static_cast<uint16_t>(frame.data[3] << 4U) | (frame.data[4] >> 4U);
  const uint16_t t = static_cast<uint16_t>((frame.data[4] & 0x0fU) << 8U) | frame.data[5];
  return MotorFeedback{
    static_cast<uint8_t>(frame.data[0] & 0x0fU),
    static_cast<uint8_t>(frame.data[0] >> 4U),
    uint_to_float(p, -limits.pmax, limits.pmax, 16U),
    uint_to_float(v, -limits.vmax, limits.vmax, 12U),
    uint_to_float(t, -limits.tmax, limits.tmax, 12U),
    frame.data[6], frame.data[7]};
}

std::optional<ParameterReply> decode_parameter_reply(const can_frame & frame)
{
  if ((frame.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0U || frame.can_dlc < 8U) {
    return std::nullopt;
  }
  if (frame.data[2] != 0x33U && frame.data[2] != 0x55U) {
    return std::nullopt;
  }
  ParameterReply reply{};
  reply.can_id = static_cast<uint16_t>(frame.data[1] << 8U) | frame.data[0];
  reply.command = frame.data[2];
  reply.register_id = frame.data[3];
  std::copy_n(frame.data + 4, 4, reply.data.begin());
  return reply;
}

float parameter_as_float(const ParameterReply & reply)
{
  float value = 0.0F;
  std::memcpy(&value, reply.data.data(), sizeof(value));
  return value;
}

uint32_t parameter_as_uint32(const ParameterReply & reply)
{
  uint32_t value = 0U;
  std::memcpy(&value, reply.data.data(), sizeof(value));
  return value;
}

}  // namespace damiao_motor_driver
