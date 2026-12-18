#include "damiao_motor_interfaces/msg/motor_state_array.hpp"
#include "damiao_motor_interfaces/srv/motor_control.hpp"
#include "px4_msgs/msg/manual_control_setpoint.hpp"
#include "rclcpp/rclcpp.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace chassis_control
{

class MotorEnableTestNode : public rclcpp::Node
{
public:
  MotorEnableTestNode()
  : Node("motor_enable_test")
  {
    const auto ids = declare_parameter<std::vector<int64_t>>("can_ids", {3});
    if (ids.empty()) {
      throw std::invalid_argument("can_ids cannot be empty");
    }
    for (const auto id : ids) {
      if (id < 1 || id > 0x7ff) {
        throw std::invalid_argument("every CAN ID must be in [1, 0x7ff]");
      }
      const auto can_id = static_cast<uint16_t>(id);
      if (std::find(can_ids_.begin(), can_ids_.end(), can_id) != can_ids_.end()) {
        throw std::invalid_argument("can_ids contains a duplicate");
      }
      can_ids_.push_back(can_id);
      motor_status_[can_id] = MotorStatus{};
    }

    aux_threshold_ = declare_parameter<double>("aux_threshold", 0.5);
    valid_abs_limit_ = declare_parameter<double>("valid_abs_limit", 1.2);
    command_interval_ms_ = declare_parameter<int>("command_interval_ms", 20);
    summary_period_ms_ = declare_parameter<int>("summary_period_ms", 1000);
    if (aux_threshold_ <= 0.0 || aux_threshold_ >= 1.0 || valid_abs_limit_ < 1.0 ||
      command_interval_ms_ < 1 ||
      summary_period_ms_ < 100)
    {
      throw std::invalid_argument("invalid threshold or timer interval");
    }

    const auto rc_topic = declare_parameter<std::string>(
      "topics.manual_control", "/fmu/out/manual_control_setpoint");
    const auto states_topic = declare_parameter<std::string>(
      "topics.motor_states", "/damiao/motor_states");
    const auto enable_service = declare_parameter<std::string>(
      "services.enable_motor", "/damiao/enable_motor");
    const auto disable_service = declare_parameter<std::string>(
      "services.disable_motor", "/damiao/disable_motor");

    auto px4_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
    rc_subscription_ = create_subscription<px4_msgs::msg::ManualControlSetpoint>(
      rc_topic, px4_qos,
      std::bind(&MotorEnableTestNode::handle_rc, this, std::placeholders::_1));
    states_subscription_ = create_subscription<damiao_motor_interfaces::msg::MotorStateArray>(
      states_topic, rclcpp::SensorDataQoS(),
      std::bind(&MotorEnableTestNode::handle_states, this, std::placeholders::_1));
    enable_client_ = create_client<damiao_motor_interfaces::srv::MotorControl>(enable_service);
    disable_client_ = create_client<damiao_motor_interfaces::srv::MotorControl>(disable_service);

    command_timer_ = create_wall_timer(
      std::chrono::milliseconds(command_interval_ms_),
      std::bind(&MotorEnableTestNode::command_step, this));
    summary_timer_ = create_wall_timer(
      std::chrono::milliseconds(summary_period_ms_),
      std::bind(&MotorEnableTestNode::print_summary, this));

    std::ostringstream ids_text;
    for (std::size_t i = 0; i < can_ids_.size(); ++i) {
      if (i != 0) {
        ids_text << ", ";
      }
      ids_text << "0x" << std::hex << can_ids_[i];
    }
    RCLCPP_INFO(
      get_logger(),
      "AUX1 motor enable test ready. Motors=[%s]. This node never publishes velocity commands.",
      ids_text.str().c_str());
    RCLCPP_INFO(
      get_logger(), "Move AUX1 once: down enables, up disables; startup position causes no action");
  }

private:
  using MotorControl = damiao_motor_interfaces::srv::MotorControl;

  struct MotorStatus
  {
    bool seen{false};
    bool ever_online{false};
    bool online{false};
    bool enabled{false};
    uint8_t status_code{0};
  };

  void handle_rc(const px4_msgs::msg::ManualControlSetpoint::SharedPtr message)
  {
    if (!message->valid ||
      message->data_source != px4_msgs::msg::ManualControlSetpoint::SOURCE_RC)
    {
      return;
    }

    const double aux1 =
      (!std::isfinite(message->aux1) || std::abs(message->aux1) > valid_abs_limit_) ?
      0.0 : message->aux1;
    bool aux_down = previous_aux_down_;
    if (aux1 > aux_threshold_) {
      aux_down = true;
    } else if (aux1 < -aux_threshold_) {
      aux_down = false;
    } else {
      return;
    }

    if (!have_aux_) {
      have_aux_ = true;
      previous_aux_down_ = aux_down;
      RCLCPP_INFO(
        get_logger(), "Initial AUX1 position recorded as %s; no command sent",
        aux_down ? "down" : "up");
      return;
    }
    if (aux_down == previous_aux_down_) {
      return;
    }
    previous_aux_down_ = aux_down;
    begin_operation(aux_down);
  }

  void begin_operation(bool enable)
  {
    ++operation_generation_;
    operation_enable_ = enable;
    next_motor_index_ = 0;
    request_pending_ = false;
    operation_active_ = true;
    RCLCPP_WARN(
      get_logger(), "AUX1 switched %s: starting sequential %s for %zu motor(s)",
      enable ? "down" : "up", enable ? "ENABLE" : "DISABLE", can_ids_.size());
  }

  void command_step()
  {
    if (!operation_active_ || request_pending_) {
      return;
    }
    if (next_motor_index_ >= can_ids_.size()) {
      operation_active_ = false;
      RCLCPP_INFO(
        get_logger(), "Sequential %s operation completed", operation_enable_ ? "ENABLE" : "DISABLE");
      print_summary();
      return;
    }

    auto client = operation_enable_ ? enable_client_ : disable_client_;
    if (!client->service_is_ready()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "%s service is not ready",
        operation_enable_ ? "Enable" : "Disable");
      return;
    }

    const uint16_t can_id = can_ids_[next_motor_index_++];
    const bool enabling = operation_enable_;
    const uint64_t generation = operation_generation_;
    auto request = std::make_shared<MotorControl::Request>();
    request->can_id = can_id;
    request_pending_ = true;
    client->async_send_request(
      request,
      [this, can_id, enabling, generation](rclcpp::Client<MotorControl>::SharedFuture future) {
        if (generation != operation_generation_) {
          return;
        }
        request_pending_ = false;
        const auto response = future.get();
        if (response->success) {
          RCLCPP_INFO(
            get_logger(), "Motor 0x%02x %s command sent: %s", can_id,
            enabling ? "ENABLE" : "DISABLE", response->message.c_str());
        } else {
          RCLCPP_ERROR(
            get_logger(), "Motor 0x%02x %s failed: %s", can_id,
            enabling ? "ENABLE" : "DISABLE", response->message.c_str());
        }
      });
  }

  void handle_states(const damiao_motor_interfaces::msg::MotorStateArray::SharedPtr message)
  {
    for (const auto & state : message->motors) {
      const auto it = motor_status_.find(state.can_id);
      if (it == motor_status_.end()) {
        continue;
      }
      auto & cached = it->second;
      const bool changed = !cached.seen || cached.online != state.online ||
        cached.enabled != state.enabled || cached.status_code != state.status_code;
      cached.seen = true;
      cached.online = state.online;
      cached.ever_online = cached.ever_online || state.online;
      cached.enabled = state.enabled;
      cached.status_code = state.status_code;
      if (changed) {
        RCLCPP_INFO(
          get_logger(), "Motor 0x%02x state: online=%s enabled=%s status=%u", state.can_id,
          state.online ? "YES" : "NO", state.enabled ? "YES" : "NO", state.status_code);
      }
    }
  }

  void print_summary()
  {
    std::ostringstream text;
    text << "Motor status:";
    std::size_t online_count = 0;
    for (const auto can_id : can_ids_) {
      const auto & status = motor_status_.at(can_id);
      if (status.online) {
        ++online_count;
      }
      text << " [0x" << std::hex << can_id << std::dec << ":";
      if (!status.seen) {
        text << "NO_STATE";
      } else {
        text << (status.online ? "ONLINE" : "OFFLINE") << ","
             << (status.enabled ? "ENABLED" : "DISABLED") << ",status="
             << static_cast<unsigned int>(status.status_code) << ",responded="
             << (status.ever_online ? "YES" : "NO");
      }
      text << "]";
    }
    text << " online=" << online_count << "/" << can_ids_.size();
    RCLCPP_INFO(get_logger(), "%s", text.str().c_str());
  }

  std::vector<uint16_t> can_ids_;
  std::unordered_map<uint16_t, MotorStatus> motor_status_;
  double aux_threshold_{0.5};
  double valid_abs_limit_{1.2};
  int command_interval_ms_{20};
  int summary_period_ms_{1000};
  bool have_aux_{false};
  bool previous_aux_down_{false};
  bool operation_active_{false};
  bool operation_enable_{false};
  bool request_pending_{false};
  std::size_t next_motor_index_{0};
  uint64_t operation_generation_{0};

  rclcpp::Subscription<px4_msgs::msg::ManualControlSetpoint>::SharedPtr rc_subscription_;
  rclcpp::Subscription<damiao_motor_interfaces::msg::MotorStateArray>::SharedPtr states_subscription_;
  rclcpp::Client<MotorControl>::SharedPtr enable_client_;
  rclcpp::Client<MotorControl>::SharedPtr disable_client_;
  rclcpp::TimerBase::SharedPtr command_timer_;
  rclcpp::TimerBase::SharedPtr summary_timer_;
};

}  // namespace chassis_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<chassis_control::MotorEnableTestNode>());
  rclcpp::shutdown();
  return 0;
}
