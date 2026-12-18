#include "damiao_motor_driver/damiao_driver_node.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <regex>
#include <stdexcept>
#include <utility>
#include <vector>

namespace damiao_motor_driver
{
namespace
{

constexpr uint8_t kEnableCommand = 0xfcU;
constexpr uint8_t kDisableCommand = 0xfdU;
constexpr uint8_t kSetZeroCommand = 0xfeU;

bool finite_and_within(double value, double absolute_limit)
{
  return std::isfinite(value) && std::abs(value) <= absolute_limit;
}

}  // namespace

DamiaoDriverNode::DamiaoDriverNode(const rclcpp::NodeOptions & options)
: Node("damiao_motor_driver", options)
{
  load_channels();
  const double state_publish_rate = declare_parameter<double>("state_publish_rate", 100.0);
  command_timeout_seconds_ = declare_parameter<double>("command_timeout", 0.1);
  feedback_timeout_seconds_ = declare_parameter<double>("feedback_timeout", 0.5);
  parameter_timeout_ms_ = declare_parameter<int>("parameter_timeout_ms", 100);
  parameter_retries_ = declare_parameter<int>("parameter_retries", 3);
  disable_on_command_timeout_ = declare_parameter<bool>("disable_on_command_timeout", true);
  disable_on_shutdown_ = declare_parameter<bool>("disable_on_shutdown", true);

  if (state_publish_rate <= 0.0 || command_timeout_seconds_ <= 0.0 ||
    feedback_timeout_seconds_ <= 0.0 || parameter_timeout_ms_ <= 0 || parameter_retries_ <= 0)
  {
    throw std::invalid_argument("rates, timeouts and retry counts must be positive");
  }

  load_motors();

  for (const auto & entry : channels_) {
    const auto & name = entry.first;
    const auto & config = entry.second.config;
    std::string error;
    if (!sockets_[name].open(
        config, [this, name](const can_frame & frame) {handle_frame(name, frame);},
        [this, name](const std::string & reason) {report_fault(name, reason);}, error))
    {
      throw std::runtime_error(config.name + ": " + error);
    }
    RCLCPP_INFO(
      get_logger(), "Opened %s mode=%s tx=%s BRS=%d", config.name.c_str(),
      config.fd ? "CANFD" : "CAN", config.tx_fd ? "CANFD" : "CAN", config.brs);
  }

  state_publisher_ = create_publisher<MotorStateArray>("motor_states", rclcpp::SensorDataQoS());
  command_subscription_ = create_subscription<MotorCommand>(
    "motor_commands", rclcpp::QoS(10).reliable(),
    std::bind(&DamiaoDriverNode::handle_command, this, std::placeholders::_1));

  enable_service_ = create_service<MotorControl>(
    "enable_motor", std::bind(
      &DamiaoDriverNode::handle_enable, this, std::placeholders::_1, std::placeholders::_2));
  disable_service_ = create_service<MotorControl>(
    "disable_motor", std::bind(
      &DamiaoDriverNode::handle_disable, this, std::placeholders::_1, std::placeholders::_2));
  set_zero_service_ = create_service<MotorControl>(
    "set_zero_position", std::bind(
      &DamiaoDriverNode::handle_set_zero, this, std::placeholders::_1, std::placeholders::_2));
  // Waiting for a register must not block commands or the command watchdog.
  parameter_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  read_parameter_service_ = create_service<ReadMotorParameter>(
    "read_parameter", std::bind(
      &DamiaoDriverNode::handle_read_parameter, this,
      std::placeholders::_1, std::placeholders::_2),
    rmw_qos_profile_services_default, parameter_group_);

  state_timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / state_publish_rate),
    std::bind(&DamiaoDriverNode::publish_states, this));
  watchdog_timer_ = create_wall_timer(
    std::chrono::milliseconds(10),
    std::bind(&DamiaoDriverNode::enforce_command_timeouts, this));

  RCLCPP_INFO(
    get_logger(),
    "Opened %zu channel(s) with %zu configured motor(s); motors remain disabled; command-timeout disable=%s",
    channels_.size(), motors_.size(), disable_on_command_timeout_ ? "enabled" : "disabled");
}

DamiaoDriverNode::~DamiaoDriverNode()
{
  if (disable_on_shutdown_) {
    disable_enabled_motors();
  }
  for (auto & entry : sockets_) {
    entry.second.close();
  }
}

void DamiaoDriverNode::load_channels()
{
  auto names = declare_parameter<std::vector<std::string>>(
    "can_interfaces", std::vector<std::string>{});
  const auto legacy = declare_parameter<std::string>("can_interface", "");
  const auto override_name = declare_parameter<std::string>("can_interface_override", "");
  const auto & overrides = get_node_parameters_interface()->get_parameter_overrides();
  if (overrides.count("can_interfaces") && (names.empty() || !legacy.empty())) {
    throw std::invalid_argument("use either can_interface or a nonempty can_interfaces list");
  }
  if (names.empty()) {
    names.push_back(legacy.empty() ? "can0" : legacy);
  }
  if (!override_name.empty() && names.size() != 1) {
    throw std::invalid_argument("can_interface override requires exactly one channel");
  }
  const std::regex valid_name("[a-zA-Z0-9_][a-zA-Z0-9_-]{0,14}");
  for (const auto & name : names) {
    auto inserted = channels_.try_emplace(name);
    auto & config = inserted.first->second.config;
    config.name = override_name.empty() ? name : override_name;
    if (!inserted.second || !std::regex_match(name, valid_name) ||
      !std::regex_match(config.name, valid_name))
    {
      throw std::invalid_argument("duplicate or invalid CAN channel: " + name);
    }
    const std::string prefix = "can_config." + name + ".";
    const auto mode = declare_parameter<std::string>(prefix + "mode", "CAN");
    const auto tx = declare_parameter<std::string>(prefix + "tx_frame", mode);
    config.fd = mode == "CANFD";
    config.tx_fd = tx == "CANFD";
    config.brs = declare_parameter<bool>(prefix + "brs", false);
    config.bitrate = declare_parameter<int>(prefix + "bitrate", 1000000);
    config.dbitrate = declare_parameter<int>(prefix + "dbitrate", 0);
    config.restart_ms = declare_parameter<int>(prefix + "restart_ms", 100);
    if ((!config.fd && mode != "CAN") || (!config.tx_fd && tx != "CAN") ||
      (!config.fd && config.tx_fd) || config.bitrate <= 0 || config.restart_ms < 0 ||
      (config.fd && config.dbitrate < config.bitrate))
    {
      throw std::invalid_argument("invalid CAN mode, tx_frame or bit timing: " + name);
    }
    // Allow switching back to classic CAN without removing dormant FD options.
    config.brs = config.tx_fd && config.brs;
  }
}

void DamiaoDriverNode::report_fault(const std::string & channel, const std::string & reason)
{
  if (!fault_.exchange(true)) {
    RCLCPP_ERROR(
      get_logger(), "%s: %s; inhibiting all motors until driver restart",
      channels_.at(channel).config.name.c_str(), reason.c_str());
  }
}

void DamiaoDriverNode::load_motors()
{
  const auto names = declare_parameter<std::vector<std::string>>(
    "motors", std::vector<std::string>{});
  for (const auto & name : names) {
    const std::string prefix = "motor_config." + name + ".";
    const auto channel = declare_parameter<std::string>(
      prefix + "channel", channels_.size() == 1 ? channels_.begin()->first : "");
    if (name.empty() || !channels_.count(channel)) {
      throw std::invalid_argument("missing or unknown channel for motor " + name + ": " + channel);
    }
    auto & bus = channels_.at(channel);
    const auto model = declare_parameter<std::string>(prefix + "motor_type", "");
    const auto can_id_value = declare_parameter<int>(prefix + "can_id", -1);
    const auto master_id_value = declare_parameter<int>(prefix + "master_id", -1);
    const auto mode_name = declare_parameter<std::string>(prefix + "control_mode", "MIT");

    const auto limits = limits_for_model(model);
    const auto mode = control_mode_from_string(mode_name);
    if (!limits) {
      throw std::invalid_argument("unsupported motor type for " + name + ": " + model);
    }
    if (!mode) {
      throw std::invalid_argument("unsupported control mode for " + name + ": " + mode_name);
    }
    if (can_id_value < 0x01 || can_id_value > 0x0f) {
      throw std::invalid_argument("can_id for " + name + " must be in [0x01, 0x0f]");
    }
    if (master_id_value < 0 || master_id_value > 0x7ff) {
      throw std::invalid_argument("master_id for " + name + " must be an 11-bit CAN ID");
    }

    const auto can_id = static_cast<uint16_t>(can_id_value);
    const auto master_id = static_cast<uint16_t>(master_id_value);
    if (motors_.count(can_id) != 0U) {
      throw std::invalid_argument("duplicate can_id in configuration");
    }
    if (bus.master_to_motor.count(master_id) != 0U) {
      throw std::invalid_argument("master_id values must be unique on one CAN bus");
    }

    MotorRecord motor{};
    motor.name = name;
    motor.model = model;
    motor.channel = channel;
    motor.can_id = can_id;
    motor.master_id = master_id;
    motor.mode = *mode;
    motor.limits = *limits;
    motor.feedback.can_id = static_cast<uint8_t>(can_id);
    motors_.emplace(can_id, motor);
    bus.master_to_motor.emplace(master_id, can_id);

    RCLCPP_INFO(
      get_logger(), "Configured %s on %s: %s CAN=0x%02x master=0x%03x mode=%s limits=(%.3f, %.3f, %.3f)",
      name.c_str(), bus.config.name.c_str(), model.c_str(), can_id, master_id,
      control_mode_to_string(*mode).c_str(),
      limits->pmax, limits->vmax, limits->tmax);
  }
}

void DamiaoDriverNode::handle_frame(const std::string & channel, const can_frame & frame)
{
  const auto & master_to_motor = channels_.at(channel).master_to_motor;
  const uint16_t frame_id = static_cast<uint16_t>(frame.can_id & CAN_SFF_MASK);

  if (const auto reply = decode_parameter_reply(frame)) {
    std::lock_guard<std::mutex> lock(parameter_reply_mutex_);
    if (parameter_pending_ && channel == pending_channel_ && reply->can_id == pending_can_id_ &&
      reply->register_id == pending_register_id_)
    {
      const auto master_it = master_to_motor.find(frame_id);
      if (master_it != master_to_motor.end() && master_it->second == reply->can_id) {
        parameter_reply_ = *reply;
        parameter_reply_cv_.notify_one();
        return;
      }
    }
  }

  std::lock_guard<std::mutex> lock(motors_mutex_);
  const auto master_it = master_to_motor.find(frame_id);
  if (master_it == master_to_motor.end()) {
    return;
  }
  auto motor_it = motors_.find(master_it->second);
  if (motor_it == motors_.end()) {
    return;
  }
  auto feedback = decode_feedback(frame, motor_it->second.limits);
  if (!feedback || feedback->can_id != motor_it->second.can_id) {
    return;
  }
  motor_it->second.feedback = *feedback;
  motor_it->second.feedback_stamp = now();
  motor_it->second.last_feedback = std::chrono::steady_clock::now();
  motor_it->second.has_feedback = true;
  motor_it->second.enabled = feedback->status_code == 1U;
}

void DamiaoDriverNode::handle_command(const MotorCommand::SharedPtr message)
{
  std::lock_guard<std::mutex> lock(motors_mutex_);
  const auto it = motors_.find(message->can_id);
  if (it == motors_.end()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "Ignoring command for unknown motor 0x%02x",
      message->can_id);
    return;
  }
  auto & motor = it->second;
  if (fault_.load()) {
    return;
  }
  if (!motor.enabled) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "Ignoring command for disabled motor %s",
      motor.name.c_str());
    return;
  }
  if (message->control_mode != static_cast<uint8_t>(motor.mode)) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Mode mismatch for %s: configured %s, command mode=%u", motor.name.c_str(),
      control_mode_to_string(motor.mode).c_str(), message->control_mode);
    return;
  }

  try {
    can_frame frame{};
    if (motor.mode == ControlMode::kMit) {
      if (!finite_and_within(message->position, motor.limits.pmax) ||
        !finite_and_within(message->velocity, motor.limits.vmax) ||
        !finite_and_within(message->torque, motor.limits.tmax) ||
        !std::isfinite(message->kp) || message->kp < 0.0 || message->kp > 500.0 ||
        !std::isfinite(message->kd) || message->kd < 0.0 || message->kd > 5.0)
      {
        throw std::invalid_argument("MIT command is non-finite or outside its mapping range");
      }
      frame = make_mit_command(
        motor.can_id, motor.limits, static_cast<float>(message->position),
        static_cast<float>(message->velocity), static_cast<float>(message->torque),
        static_cast<float>(message->kp), static_cast<float>(message->kd));
    } else if (motor.mode == ControlMode::kPositionVelocity) {
      if (!finite_and_within(message->position, motor.limits.pmax) ||
        !finite_and_within(message->velocity, motor.limits.vmax))
      {
        throw std::invalid_argument("position-velocity command is outside configured limits");
      }
      frame = make_position_velocity_command(
        motor.can_id, static_cast<float>(message->position),
        static_cast<float>(message->velocity));
    } else {
      if (!finite_and_within(message->velocity, motor.limits.vmax)) {
        throw std::invalid_argument("velocity command is outside configured limits");
      }
      frame = make_velocity_command(motor.can_id, static_cast<float>(message->velocity));
    }

    if (send_frame(motor.channel, frame, "motor command")) {
      motor.last_command = std::chrono::steady_clock::now();
      motor.last_disable_attempt = SteadyTime{};
      motor.has_command = true;
    }
  } catch (const std::exception & exception) {
    RCLCPP_ERROR(get_logger(), "Rejected command for %s: %s", motor.name.c_str(), exception.what());
  }
}

void DamiaoDriverNode::publish_states()
{
  MotorStateArray message;
  message.header.stamp = now();
  if (channels_.size() == 1) {
    message.header.frame_id = channels_.begin()->second.config.name;
  }
  const auto steady_now = std::chrono::steady_clock::now();

  std::lock_guard<std::mutex> lock(motors_mutex_);
  message.motors.reserve(motors_.size());
  for (const auto & item : motors_) {
    const auto & motor = item.second;
    damiao_motor_interfaces::msg::MotorState state;
    state.stamp = motor.feedback_stamp;
    state.name = motor.name;
    state.can_interface = channels_.at(motor.channel).config.name;
    state.motor_type = motor.model;
    state.can_id = motor.can_id;
    state.master_id = motor.master_id;
    state.control_mode = static_cast<uint8_t>(motor.mode);
    state.position = motor.feedback.position;
    state.velocity = motor.feedback.velocity;
    state.torque = motor.feedback.torque;
    state.mos_temperature = motor.feedback.mos_temperature;
    state.rotor_temperature = motor.feedback.rotor_temperature;
    state.status_code = motor.feedback.status_code;
    state.enabled = motor.enabled;
    state.online = motor.has_feedback &&
      std::chrono::duration<double>(steady_now - motor.last_feedback).count() <=
      feedback_timeout_seconds_;
    state.pmax = motor.limits.pmax;
    state.vmax = motor.limits.vmax;
    state.tmax = motor.limits.tmax;
    state.limit_source = state.LIMIT_SOURCE_HARDCODED;
    message.motors.push_back(std::move(state));
  }
  state_publisher_->publish(message);
}

void DamiaoDriverNode::enforce_command_timeouts()
{
  const bool fault = fault_.load();
  if (!fault && !disable_on_command_timeout_) {
    return;
  }
  const auto steady_now = std::chrono::steady_clock::now();
  constexpr auto kDisableRetryInterval = std::chrono::milliseconds(100);
  std::lock_guard<std::mutex> lock(motors_mutex_);
  for (auto & item : motors_) {
    auto & motor = item.second;
    if (!motor.enabled || (!fault && !motor.has_command)) {
      continue;
    }
    if (!fault && std::chrono::duration<double>(steady_now - motor.last_command).count() <=
      command_timeout_seconds_)
    {
      continue;
    }
    if (motor.last_disable_attempt != SteadyTime{} &&
      steady_now - motor.last_disable_attempt < kDisableRetryInterval)
    {
      continue;
    }
    motor.last_disable_attempt = steady_now;
    try {
      const auto frame = make_control_command(motor.can_id, motor.mode, kDisableCommand);
      if (send_frame(motor.channel, frame, "watchdog disable", false)) {
        motor.enabled = false;
        motor.has_command = false;
        RCLCPP_ERROR(
          get_logger(), "Watchdog stop for %s; disable command sent", motor.name.c_str());
      } else {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Watchdog disable for %s cannot enter the CAN TX queue; retrying at 10 Hz",
          motor.name.c_str());
      }
    } catch (const std::exception & exception) {
      RCLCPP_ERROR(get_logger(), "Cannot disable %s: %s", motor.name.c_str(), exception.what());
    }
  }
}

void DamiaoDriverNode::handle_enable(
  const MotorControl::Request::SharedPtr request, MotorControl::Response::SharedPtr response)
{
  response->success = send_special_command(request->can_id, kEnableCommand, response->message);
}

void DamiaoDriverNode::handle_disable(
  const MotorControl::Request::SharedPtr request, MotorControl::Response::SharedPtr response)
{
  response->success = send_special_command(request->can_id, kDisableCommand, response->message);
}

void DamiaoDriverNode::handle_set_zero(
  const MotorControl::Request::SharedPtr request, MotorControl::Response::SharedPtr response)
{
  response->success = send_special_command(request->can_id, kSetZeroCommand, response->message);
}

bool DamiaoDriverNode::send_special_command(
  uint16_t can_id, uint8_t command, std::string & message)
{
  std::lock_guard<std::mutex> lock(motors_mutex_);
  const auto it = motors_.find(can_id);
  if (it == motors_.end()) {
    message = "unknown can_id";
    return false;
  }
  if (fault_.load() && command != kDisableCommand) {
    message = "CAN fault latched; restart driver after checking all channels";
    return false;
  }
  if (command == kSetZeroCommand && it->second.enabled) {
    message = "refusing to set zero while the motor is enabled";
    return false;
  }
  try {
    const auto frame = make_control_command(can_id, it->second.mode, command);
    if (!send_frame(it->second.channel, frame, "motor service command")) {
      message = "CAN transmission failed";
      return false;
    }
  } catch (const std::exception & exception) {
    message = exception.what();
    return false;
  }

  if (command == kEnableCommand) {
    it->second.enabled = true;
    it->second.has_command = false;
    it->second.last_disable_attempt = SteadyTime{};
    message = "enable command sent";
  } else if (command == kDisableCommand) {
    it->second.enabled = false;
    it->second.has_command = false;
    message = "disable command sent";
  } else {
    message = "set-zero command sent";
  }
  return true;
}

void DamiaoDriverNode::handle_read_parameter(
  const ReadMotorParameter::Request::SharedPtr request,
  ReadMotorParameter::Response::SharedPtr response)
{
  std::string channel;
  uint16_t master_id = 0U;
  {
    std::lock_guard<std::mutex> lock(motors_mutex_);
    const auto it = motors_.find(request->can_id);
    if (it == motors_.end()) {
      response->success = false;
      response->message = "unknown can_id";
      return;
    }
    master_id = it->second.master_id;
    channel = it->second.channel;
  }

  std::unique_lock<std::mutex> transaction_lock(parameter_transaction_mutex_);
  for (int attempt = 1; attempt <= parameter_retries_; ++attempt) {
    {
      std::lock_guard<std::mutex> reply_lock(parameter_reply_mutex_);
      pending_channel_ = channel;
      pending_can_id_ = request->can_id;
      pending_register_id_ = request->register_id;
      parameter_pending_ = true;
      parameter_reply_.reset();
    }

    if (!send_frame(
        channel, make_read_parameter_command(request->can_id, request->register_id),
        "read-parameter request"))
    {
      continue;
    }

    std::unique_lock<std::mutex> reply_lock(parameter_reply_mutex_);
    const bool received = parameter_reply_cv_.wait_for(
      reply_lock, std::chrono::milliseconds(parameter_timeout_ms_),
      [this]() {return parameter_reply_.has_value();});
    if (received) {
      const auto reply = *parameter_reply_;
      parameter_pending_ = false;
      reply_lock.unlock();

      response->success = true;
      if (is_uint32_register(request->register_id)) {
        response->value_type = 1U;
        response->uint_value = parameter_as_uint32(reply);
      } else {
        response->value_type = 0U;
        response->float_value = parameter_as_float(reply);
      }
      response->message = "parameter reply received from configured master ID " +
        std::to_string(master_id);
      return;
    }
  }

  {
    std::lock_guard<std::mutex> reply_lock(parameter_reply_mutex_);
    parameter_pending_ = false;
  }
  response->success = false;
  response->message = "parameter read timed out after " +
    std::to_string(parameter_retries_) + " attempt(s)";
}

bool DamiaoDriverNode::send_frame(
  const std::string & channel, const can_frame & frame, const std::string & description,
  bool log_error)
{
  std::string error;
  if (!sockets_.at(channel).send(frame, error)) {
    report_fault(channel, error);
    if (log_error) {
      RCLCPP_ERROR(
        get_logger(), "%s: %s failed: %s",
        channels_.at(channel).config.name.c_str(), description.c_str(), error.c_str());
    }
    return false;
  }
  return true;
}

void DamiaoDriverNode::disable_enabled_motors()
{
  std::lock_guard<std::mutex> lock(motors_mutex_);
  for (auto & item : motors_) {
    auto & motor = item.second;
    if (!motor.enabled) {
      continue;
    }
    try {
      const auto frame = make_control_command(motor.can_id, motor.mode, kDisableCommand);
      send_frame(motor.channel, frame, "shutdown disable");
      motor.enabled = false;
    } catch (const std::exception & exception) {
      RCLCPP_ERROR(
        get_logger(), "Shutdown disable failed for %s: %s",
        motor.name.c_str(), exception.what());
    }
  }
}

}  // namespace damiao_motor_driver
