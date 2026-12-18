#include "chassis_control/mecanum_chassis_node.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <vector>

namespace chassis_control
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr uint8_t kVelocityMode = damiao_motor_interfaces::msg::MotorCommand::MODE_VELOCITY;
}

MecanumChassisNode::MecanumChassisNode(const rclcpp::NodeOptions & options)
: Node("mecanum_chassis", options)
{
  const auto ids = declare_parameter<std::vector<int64_t>>(
    "motors.can_ids", {2, 1, 3, 4});
  const auto directions = declare_parameter<std::vector<double>>(
    "motors.directions", {-1.0, 1.0, -1.0, 1.0});
  if (ids.size() != 4 || directions.size() != 4) {
    throw std::invalid_argument("motors.can_ids and motors.directions must each contain four values");
  }
  for (std::size_t i = 0; i < 4; ++i) {
    if (ids[i] < 1 || ids[i] > 0x7ff) {
      throw std::invalid_argument("every motor CAN ID must be in [1, 0x7ff]");
    }
    if (directions[i] != 1.0 && directions[i] != -1.0) {
      throw std::invalid_argument("every motor direction must be exactly 1.0 or -1.0");
    }
    can_ids_[i] = static_cast<uint16_t>(ids[i]);
    directions_[i] = directions[i];
  }

  wheel_radius_ = declare_parameter<double>("mecanum.wheel_radius", wheel_radius_);
  wheel_base_ = declare_parameter<double>("mecanum.wheel_base", wheel_base_);
  track_width_ = declare_parameter<double>("mecanum.track_width", track_width_);
  max_linear_speed_ = declare_parameter<double>("limits.max_linear_speed", max_linear_speed_);
  max_angular_speed_ = declare_parameter<double>("limits.max_angular_speed", max_angular_speed_);
  max_wheel_speed_ = declare_parameter<double>("limits.max_wheel_speed", max_wheel_speed_);
  max_linear_acceleration_ =
    declare_parameter<double>("limits.max_linear_acceleration", max_linear_acceleration_);
  max_angular_acceleration_ =
    declare_parameter<double>("limits.max_angular_acceleration", max_angular_acceleration_);
  deadband_ = declare_parameter<double>("rc.deadband", deadband_);
  rc_valid_abs_limit_ =
    declare_parameter<double>("rc.valid_abs_limit", rc_valid_abs_limit_);
  aux_threshold_ = declare_parameter<double>("rc.aux_threshold", aux_threshold_);
  rc_timeout_ = declare_parameter<double>("safety.rc_timeout", rc_timeout_);
  attitude_timeout_ = declare_parameter<double>("safety.attitude_timeout", attitude_timeout_);
  control_rate_ = declare_parameter<double>("control.rate", control_rate_);
  heading_closed_loop_ = declare_parameter<bool>("heading.closed_loop", false);
  heading_kp_ = declare_parameter<double>("heading.kp", heading_kp_);
  heading_ki_ = declare_parameter<double>("heading.ki", heading_ki_);
  heading_kd_ = declare_parameter<double>("heading.kd", heading_kd_);
  heading_integral_limit_ =
    declare_parameter<double>("heading.integral_limit", heading_integral_limit_);

  if (wheel_radius_ <= 0.0 || wheel_base_ <= 0.0 || track_width_ <= 0.0 ||
    max_linear_speed_ <= 0.0 || max_angular_speed_ <= 0.0 || max_wheel_speed_ <= 0.0 ||
    max_linear_acceleration_ <= 0.0 || max_angular_acceleration_ <= 0.0 ||
    control_rate_ <= 0.0 || rc_timeout_ <= 0.0 || attitude_timeout_ <= 0.0 ||
    deadband_ < 0.0 || deadband_ >= 1.0 || rc_valid_abs_limit_ < 1.0 ||
    aux_threshold_ <= 0.0 || aux_threshold_ >= 1.0)
  {
    throw std::invalid_argument("invalid non-positive chassis parameter or RC threshold");
  }

  const auto rc_topic = declare_parameter<std::string>(
    "topics.manual_control", "/fmu/out/manual_control_setpoint");
  const auto attitude_topic = declare_parameter<std::string>(
    "topics.attitude", "/fmu/out/vehicle_attitude");
  const auto command_topic = declare_parameter<std::string>(
    "topics.motor_commands", "/damiao/motor_commands");
  const auto enable_service = declare_parameter<std::string>(
    "services.enable_motor", "/damiao/enable_motor");
  const auto disable_service = declare_parameter<std::string>(
    "services.disable_motor", "/damiao/disable_motor");

  auto px4_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
  rc_subscription_ = create_subscription<ManualControlSetpoint>(
    rc_topic, px4_qos,
    std::bind(&MecanumChassisNode::handle_manual_control, this, std::placeholders::_1));
  attitude_subscription_ = create_subscription<VehicleAttitude>(
    attitude_topic, px4_qos,
    std::bind(&MecanumChassisNode::handle_attitude, this, std::placeholders::_1));
  motor_command_publisher_ = create_publisher<MotorCommand>(command_topic, rclcpp::QoS(10).reliable());
  enable_client_ = create_client<MotorControl>(enable_service);
  disable_client_ = create_client<MotorControl>(disable_service);

  last_control_step_ = std::chrono::steady_clock::now();
  control_timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / control_rate_),
    std::bind(&MecanumChassisNode::control_step, this));

  RCLCPP_INFO(
    get_logger(), "Mecanum chassis ready in %s heading mode; startup state is disabled",
    heading_closed_loop_ ? "closed-loop" : "open-loop");
}

MecanumChassisNode::~MecanumChassisNode()
{
  // The motor driver's own command watchdog disables motors if this node disappears.
  if (state_ == State::kEnabled || state_ == State::kEnabling) {
    RCLCPP_WARN(get_logger(), "Chassis node stopping; motor driver watchdog will disable motors");
  }
}

void MecanumChassisNode::handle_manual_control(const ManualControlSetpoint::SharedPtr message)
{
  manual_control_ = *message;
  have_rc_ = true;
  last_rc_ = std::chrono::steady_clock::now();

  if (!message->valid || message->data_source != ManualControlSetpoint::SOURCE_RC ||
    !std::isfinite(message->aux1))
  {
    request_disable_all("invalid RC input");
    have_aux_ = false;
    return;
  }

  const double aux1 = sanitize_rc(message->aux1, rc_valid_abs_limit_);
  bool aux_down = previous_aux_down_;
  if (aux1 > aux_threshold_) {
    aux_down = true;
  } else if (aux1 < -aux_threshold_) {
    aux_down = false;
  } else {
    return;  // Ignore the indeterminate switch region.
  }

  if (!have_aux_) {
    previous_aux_down_ = aux_down;
    have_aux_ = true;
    return;  // Never enable merely because the node started with AUX1 down.
  }

  if (aux_down != previous_aux_down_) {
    previous_aux_down_ = aux_down;
    if (aux_down) {
      request_enable_all();
    } else {
      request_disable_all("AUX1 switched up");
    }
  }
}

void MecanumChassisNode::handle_attitude(const VehicleAttitude::SharedPtr message)
{
  yaw_ = yaw_from_quaternion(message->q);
  have_attitude_ = std::isfinite(yaw_);
  last_attitude_ = std::chrono::steady_clock::now();
}

void MecanumChassisNode::control_step()
{
  const auto now = std::chrono::steady_clock::now();
  double dt = std::chrono::duration<double>(now - last_control_step_).count();
  last_control_step_ = now;
  dt = std::clamp(dt, 0.0, 0.05);

  if (!have_rc_ || !manual_control_.valid || manual_control_.data_source !=
    ManualControlSetpoint::SOURCE_RC ||
    std::chrono::duration<double>(now - last_rc_).count() > rc_timeout_)
  {
    request_disable_all("RC timeout");
    return;
  }
  if (heading_closed_loop_ && (!have_attitude_ ||
    std::chrono::duration<double>(now - last_attitude_).count() > attitude_timeout_))
  {
    request_disable_all("attitude timeout in closed-loop mode");
    return;
  }

  if (state_ == State::kEnabling) {
    publish_zero_commands();
    return;
  }
  if (state_ != State::kEnabled) {
    return;
  }

  const double target_vx =
    apply_deadband(manual_control_.pitch, deadband_, rc_valid_abs_limit_) * max_linear_speed_;
  const double target_vy =
    apply_deadband(manual_control_.roll, deadband_, rc_valid_abs_limit_) * max_linear_speed_;
  const double yaw_input = apply_deadband(manual_control_.yaw, deadband_, rc_valid_abs_limit_);
  vx_ = slew(vx_, target_vx, max_linear_acceleration_ * dt);
  vy_ = slew(vy_, target_vy, max_linear_acceleration_ * dt);

  double target_wz = yaw_input * max_angular_speed_;
  if (heading_closed_loop_) {
    target_heading_ = wrap_pi(target_heading_ + target_wz * dt);
    const double error = wrap_pi(target_heading_ - yaw_);
    heading_integral_ = std::clamp(
      heading_integral_ + error * dt, -heading_integral_limit_, heading_integral_limit_);
    const double derivative = dt > 1e-6 ? wrap_pi(error - previous_heading_error_) / dt : 0.0;
    previous_heading_error_ = error;
    target_wz = std::clamp(
      heading_kp_ * error + heading_ki_ * heading_integral_ + heading_kd_ * derivative,
      -max_angular_speed_, max_angular_speed_);
  }
  wz_ = slew(wz_, target_wz, max_angular_acceleration_ * dt);
  publish_wheel_commands(inverse_kinematics(vx_, vy_, wz_));
}

void MecanumChassisNode::request_enable_all()
{
  if (state_ == State::kEnabled || state_ == State::kEnabling) {
    return;
  }
  if (heading_closed_loop_ && !have_attitude_) {
    RCLCPP_ERROR(get_logger(), "Cannot enable: no vehicle attitude has been received");
    return;
  }
  if (!enable_client_->service_is_ready()) {
    RCLCPP_ERROR(get_logger(), "Cannot enable: motor enable service is not ready");
    return;
  }

  state_ = State::kEnabling;
  service_responses_ = 0;
  service_failure_ = false;
  const uint64_t generation = ++service_generation_;
  vx_ = vy_ = wz_ = 0.0;
  target_heading_ = yaw_;
  previous_heading_error_ = 0.0;
  heading_integral_ = 0.0;

  for (const auto can_id : can_ids_) {
    auto request = std::make_shared<MotorControl::Request>();
    request->can_id = can_id;
    enable_client_->async_send_request(
      request, [this, can_id, generation](rclcpp::Client<MotorControl>::SharedFuture future) {
        if (generation != service_generation_ || state_ != State::kEnabling) {
          return;
        }
        const auto response = future.get();
        if (!response->success) {
          service_failure_ = true;
          RCLCPP_ERROR(
            get_logger(), "Failed to enable motor 0x%02x: %s", can_id,
            response->message.c_str());
        }
        ++service_responses_;
        if (service_responses_ == can_ids_.size()) {
          if (service_failure_) {
            request_disable_all("one or more enable requests failed");
          } else {
            state_ = State::kEnabled;
            RCLCPP_INFO(get_logger(), "All chassis motors enabled");
          }
        }
      });
  }
}

void MecanumChassisNode::request_disable_all(const std::string & reason)
{
  if (state_ == State::kDisabled || state_ == State::kDisabling) {
    return;
  }
  state_ = State::kDisabling;
  ++service_generation_;
  vx_ = vy_ = wz_ = 0.0;
  service_responses_ = 0;
  service_failure_ = false;
  RCLCPP_WARN(get_logger(), "Disabling all chassis motors: %s", reason.c_str());

  if (!disable_client_->service_is_ready()) {
    RCLCPP_ERROR(
      get_logger(), "Disable service is not ready; relying on motor driver command watchdog");
    state_ = State::kDisabled;
    return;
  }
  const uint64_t generation = service_generation_;
  for (const auto can_id : can_ids_) {
    auto request = std::make_shared<MotorControl::Request>();
    request->can_id = can_id;
    disable_client_->async_send_request(
      request, [this, can_id, generation](rclcpp::Client<MotorControl>::SharedFuture future) {
        if (generation != service_generation_ || state_ != State::kDisabling) {
          return;
        }
        const auto response = future.get();
        if (!response->success) {
          service_failure_ = true;
          RCLCPP_ERROR(
            get_logger(), "Failed to disable motor 0x%02x: %s", can_id,
            response->message.c_str());
        }
        ++service_responses_;
        if (service_responses_ == can_ids_.size()) {
          state_ = State::kDisabled;
          if (service_failure_) {
            RCLCPP_ERROR(get_logger(), "One or more motor disable requests failed");
          } else {
            RCLCPP_INFO(get_logger(), "All chassis motors disabled");
          }
        }
      });
  }
}

void MecanumChassisNode::publish_zero_commands()
{
  publish_wheel_commands({0.0, 0.0, 0.0, 0.0});
}

void MecanumChassisNode::publish_wheel_commands(const std::array<double, 4> & wheel_speed)
{
  for (std::size_t i = 0; i < wheel_speed.size(); ++i) {
    MotorCommand message;
    message.can_id = can_ids_[i];
    message.control_mode = kVelocityMode;
    message.velocity = wheel_speed[i] * directions_[i];
    motor_command_publisher_->publish(message);
  }
}

std::array<double, 4> MecanumChassisNode::inverse_kinematics(
  double vx, double vy, double wz) const
{
  const double rotation_arm = (wheel_base_ + track_width_) * 0.5;
  // RC/body convention used here: +x forward, +y right and +yaw clockwise.
  // Wheel order is FL, FR, RL, RR.
  std::array<double, 4> wheel_speed{
    (vx + vy + rotation_arm * wz) / wheel_radius_,
    (vx - vy - rotation_arm * wz) / wheel_radius_,
    (vx - vy + rotation_arm * wz) / wheel_radius_,
    (vx + vy - rotation_arm * wz) / wheel_radius_};

  double largest = 0.0;
  for (const double speed : wheel_speed) {
    largest = std::max(largest, std::abs(speed));
  }
  if (largest > max_wheel_speed_) {
    const double scale = max_wheel_speed_ / largest;
    for (auto & speed : wheel_speed) {
      speed *= scale;
    }
  }
  return wheel_speed;
}

double MecanumChassisNode::sanitize_rc(double value, double valid_abs_limit)
{
  if (!std::isfinite(value) || std::abs(value) > valid_abs_limit) {
    return 0.0;
  }
  return value;
}

double MecanumChassisNode::apply_deadband(
  double value, double deadband, double valid_abs_limit)
{
  value = sanitize_rc(value, valid_abs_limit);
  if (std::abs(value) <= deadband) {
    return 0.0;
  }
  return std::clamp(
    std::copysign((std::abs(value) - deadband) / (1.0 - deadband), value), -1.0, 1.0);
}

double MecanumChassisNode::slew(double current, double target, double max_change)
{
  return current + std::clamp(target - current, -max_change, max_change);
}

double MecanumChassisNode::wrap_pi(double angle)
{
  return std::remainder(angle, 2.0 * kPi);
}

double MecanumChassisNode::yaw_from_quaternion(const std::array<float, 4> & q)
{
  const double w = q[0];
  const double x = q[1];
  const double y = q[2];
  const double z = q[3];
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

}  // namespace chassis_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<chassis_control::MecanumChassisNode>());
  rclcpp::shutdown();
  return 0;
}
