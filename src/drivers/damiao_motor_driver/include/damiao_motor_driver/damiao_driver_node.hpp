#pragma once

#include "damiao_motor_driver/damiao_protocol.hpp"
#include "damiao_motor_driver/socket_can.hpp"

#include "damiao_motor_interfaces/msg/motor_command.hpp"
#include "damiao_motor_interfaces/msg/motor_state_array.hpp"
#include "damiao_motor_interfaces/srv/motor_control.hpp"
#include "damiao_motor_interfaces/srv/read_motor_parameter.hpp"
#include "rclcpp/rclcpp.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>

namespace damiao_motor_driver
{

class DamiaoDriverNode : public rclcpp::Node
{
public:
  explicit DamiaoDriverNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~DamiaoDriverNode() override;

private:
  friend class DriverTest;
  using MotorCommand = damiao_motor_interfaces::msg::MotorCommand;
  using MotorStateArray = damiao_motor_interfaces::msg::MotorStateArray;
  using MotorControl = damiao_motor_interfaces::srv::MotorControl;
  using ReadMotorParameter = damiao_motor_interfaces::srv::ReadMotorParameter;
  using SteadyTime = std::chrono::steady_clock::time_point;

  struct MotorRecord
  {
    std::string name;
    std::string model;
    std::string channel;
    uint16_t can_id;
    uint16_t master_id;
    ControlMode mode;
    MotorLimits limits;
    MotorFeedback feedback{};
    rclcpp::Time feedback_stamp{0, 0, RCL_ROS_TIME};
    SteadyTime last_feedback{};
    SteadyTime last_command{};
    SteadyTime last_disable_attempt{};
    bool has_feedback{false};
    bool has_command{false};
    bool enabled{false};
  };

  void load_channels();
  void load_motors();
  void report_fault(const std::string & channel, const std::string & reason);
  void handle_frame(const std::string & channel, const can_frame & frame);
  void handle_command(const MotorCommand::SharedPtr message);
  void publish_states();
  void enforce_command_timeouts();

  void handle_enable(
    const MotorControl::Request::SharedPtr request, MotorControl::Response::SharedPtr response);
  void handle_disable(
    const MotorControl::Request::SharedPtr request, MotorControl::Response::SharedPtr response);
  void handle_set_zero(
    const MotorControl::Request::SharedPtr request, MotorControl::Response::SharedPtr response);
  void handle_read_parameter(
    const ReadMotorParameter::Request::SharedPtr request,
    ReadMotorParameter::Response::SharedPtr response);

  bool send_special_command(uint16_t can_id, uint8_t command, std::string & message);
  bool send_frame(
    const std::string & channel, const can_frame & frame, const std::string & description,
    bool log_error = true);
  void disable_enabled_motors();

  struct Channel
  {
    CanChannel config;
    std::unordered_map<uint16_t, uint16_t> master_to_motor;
  };

  std::unordered_map<std::string, Channel> channels_;
  std::atomic_bool fault_{false};
  double command_timeout_seconds_{0.1};
  double feedback_timeout_seconds_{0.5};
  int parameter_timeout_ms_{100};
  int parameter_retries_{3};
  bool disable_on_command_timeout_{true};
  bool disable_on_shutdown_{true};

  std::mutex motors_mutex_;
  std::unordered_map<uint16_t, MotorRecord> motors_;

  std::mutex parameter_transaction_mutex_;
  std::mutex parameter_reply_mutex_;
  std::condition_variable parameter_reply_cv_;
  std::string pending_channel_;
  uint16_t pending_can_id_{0};
  uint8_t pending_register_id_{0};
  bool parameter_pending_{false};
  std::optional<ParameterReply> parameter_reply_;

  rclcpp::Subscription<MotorCommand>::SharedPtr command_subscription_;
  rclcpp::Publisher<MotorStateArray>::SharedPtr state_publisher_;
  rclcpp::Service<MotorControl>::SharedPtr enable_service_;
  rclcpp::Service<MotorControl>::SharedPtr disable_service_;
  rclcpp::Service<MotorControl>::SharedPtr set_zero_service_;
  rclcpp::CallbackGroup::SharedPtr parameter_group_;
  rclcpp::Service<ReadMotorParameter>::SharedPtr read_parameter_service_;
  rclcpp::TimerBase::SharedPtr state_timer_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;

  // Destroy and join receivers first, including on partial construction failure.
  std::unordered_map<std::string, SocketCan> sockets_;
};

}  // namespace damiao_motor_driver
