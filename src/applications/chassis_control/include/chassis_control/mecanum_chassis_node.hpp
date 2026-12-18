#pragma once

#include "damiao_motor_interfaces/msg/motor_command.hpp"
#include "damiao_motor_interfaces/srv/motor_control.hpp"
#include "px4_msgs/msg/manual_control_setpoint.hpp"
#include "px4_msgs/msg/vehicle_attitude.hpp"
#include "rclcpp/rclcpp.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <string>

namespace chassis_control
{

class MecanumChassisNode : public rclcpp::Node
{
public:
  explicit MecanumChassisNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~MecanumChassisNode() override;

private:
  using MotorCommand = damiao_motor_interfaces::msg::MotorCommand;
  using MotorControl = damiao_motor_interfaces::srv::MotorControl;
  using ManualControlSetpoint = px4_msgs::msg::ManualControlSetpoint;
  using VehicleAttitude = px4_msgs::msg::VehicleAttitude;
  using SteadyTime = std::chrono::steady_clock::time_point;

  enum class State {kDisabled, kEnabling, kEnabled, kDisabling};

  void handle_manual_control(const ManualControlSetpoint::SharedPtr message);
  void handle_attitude(const VehicleAttitude::SharedPtr message);
  void control_step();
  void request_enable_all();
  void request_disable_all(const std::string & reason);
  void publish_zero_commands();
  void publish_wheel_commands(const std::array<double, 4> & wheel_speed);
  std::array<double, 4> inverse_kinematics(double vx, double vy, double wz) const;
  static double sanitize_rc(double value, double valid_abs_limit);
  static double apply_deadband(double value, double deadband, double valid_abs_limit);
  static double slew(double current, double target, double max_change);
  static double wrap_pi(double angle);
  static double yaw_from_quaternion(const std::array<float, 4> & q);

  std::array<uint16_t, 4> can_ids_{};
  std::array<double, 4> directions_{};
  double wheel_radius_{0.05};
  double wheel_base_{0.333};
  double track_width_{0.333};
  double max_linear_speed_{1.0};
  double max_angular_speed_{1.0};
  double max_wheel_speed_{4.0};
  double max_linear_acceleration_{1.0};
  double max_angular_acceleration_{2.0};
  double deadband_{0.05};
  double rc_valid_abs_limit_{1.2};
  double aux_threshold_{0.5};
  double rc_timeout_{0.25};
  double attitude_timeout_{0.25};
  double control_rate_{200.0};
  bool heading_closed_loop_{false};
  double heading_kp_{3.0};
  double heading_ki_{0.0};
  double heading_kd_{0.1};
  double heading_integral_limit_{0.5};

  State state_{State::kDisabled};
  ManualControlSetpoint manual_control_{};
  bool have_rc_{false};
  bool have_aux_{false};
  bool previous_aux_down_{false};
  SteadyTime last_rc_{};
  bool have_attitude_{false};
  double yaw_{0.0};
  SteadyTime last_attitude_{};
  double target_heading_{0.0};
  double previous_heading_error_{0.0};
  double heading_integral_{0.0};
  double vx_{0.0};
  double vy_{0.0};
  double wz_{0.0};
  SteadyTime last_control_step_{};
  std::size_t service_responses_{0};
  bool service_failure_{false};
  uint64_t service_generation_{0};

  rclcpp::Subscription<ManualControlSetpoint>::SharedPtr rc_subscription_;
  rclcpp::Subscription<VehicleAttitude>::SharedPtr attitude_subscription_;
  rclcpp::Publisher<MotorCommand>::SharedPtr motor_command_publisher_;
  rclcpp::Client<MotorControl>::SharedPtr enable_client_;
  rclcpp::Client<MotorControl>::SharedPtr disable_client_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

}  // namespace chassis_control
