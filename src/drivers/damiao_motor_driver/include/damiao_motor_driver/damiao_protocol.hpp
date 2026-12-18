#pragma once

#include <linux/can.h>

#include <array>
#include <cstdint>
#include <optional>
#include <string>

namespace damiao_motor_driver
{

enum class ControlMode : uint8_t
{
  kMit = 1,
  kPositionVelocity = 2,
  kVelocity = 3,
};

struct MotorLimits
{
  float pmax;
  float vmax;
  float tmax;
};

struct MotorFeedback
{
  uint8_t can_id;
  uint8_t status_code;
  float position;
  float velocity;
  float torque;
  uint8_t mos_temperature;
  uint8_t rotor_temperature;
};

struct ParameterReply
{
  uint16_t can_id;
  uint8_t command;
  uint8_t register_id;
  std::array<uint8_t, 4> data;
};

std::optional<MotorLimits> limits_for_model(const std::string & model);
std::optional<ControlMode> control_mode_from_string(const std::string & mode);
std::string control_mode_to_string(ControlMode mode);
bool is_uint32_register(uint8_t register_id);

can_frame make_control_command(uint16_t can_id, ControlMode mode, uint8_t command);
can_frame make_mit_command(
  uint16_t can_id, const MotorLimits & limits, float position, float velocity,
  float torque, float kp, float kd);
can_frame make_position_velocity_command(
  uint16_t can_id, float position, float velocity);
can_frame make_velocity_command(uint16_t can_id, float velocity);
can_frame make_read_parameter_command(uint16_t can_id, uint8_t register_id);

std::optional<MotorFeedback> decode_feedback(
  const can_frame & frame, const MotorLimits & limits);
std::optional<ParameterReply> decode_parameter_reply(const can_frame & frame);
float parameter_as_float(const ParameterReply & reply);
uint32_t parameter_as_uint32(const ParameterReply & reply);

}  // namespace damiao_motor_driver
