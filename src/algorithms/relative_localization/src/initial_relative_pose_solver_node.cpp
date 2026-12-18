#include "io/online_storage.hpp"
#include "online_se/localization_runtime.hpp"

#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces/msg/current_relative_pose_array.hpp"
#include "robot_interfaces/msg/initial_relative_transform_array.hpp"
#include "robot_interfaces/msg/localization_input.hpp"
#include "std_msgs/msg/string.hpp"

#include <QJsonDocument>
#include <QUuid>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <optional>
#include <thread>
#include <unordered_set>

namespace online_localization
{
namespace
{
using Clock = std::chrono::steady_clock;
using Input = robot_interfaces::msg::LocalizationInput;
using Fixed = robot_interfaces::msg::InitialRelativeTransformArray;
using Current = robot_interfaces::msg::CurrentRelativePoseArray;
using Peer = robot_interfaces::msg::CurrentRelativePose;

std::string new_id() {return QUuid::createUuid().toString(QUuid::WithoutBraces).toStdString();}

int64_t steady_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}

geometry_msgs::msg::Quaternion rotation(const Eigen::Quaterniond & quaternion)
{
  geometry_msgs::msg::Quaternion result;
  result.x = quaternion.x();
  result.y = quaternion.y();
  result.z = quaternion.z();
  result.w = quaternion.w();
  return result;
}

template<typename Point>
void set_position(Point & output, const Eigen::Vector3d & position)
{
  output.x = position.x();
  output.y = position.y();
  output.z = position.z();
}

Observation observation(const Input & message)
{
  const auto & raw = message.observation;
  const auto & pose = raw.odom.pose.pose;
  Observation result{raw.id, raw.system_time, message.receive_seq, message.receive_steady_ns,
    {pose.position.x, pose.position.y, pose.position.z},
    {pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w}, {}};
  for (const auto & range : raw.distances) {
    result.ranges.push_back({range.id, range.dis, range.fp_rssi, range.rx_rssi});
  }
  return result;
}
}  // namespace

class LocalizationNode : public rclcpp::Node
{
public:
  LocalizationNode()
  : Node("initial_relative_pose_solver"),
    config_(configuration()),
    algorithm_(declare_parameter<std::string>("algorithm", "v2_huber_graph_3d")),
    mode_(pose_mode(algorithm_)),
    runtime_(algorithm_, config_),
    tracker_(config_.max_gap_ms, milliseconds("odom_cache_sec", 3.0),
      milliseconds("odom_timeout_sec", 1.0), config_.reset_ms, mode_)
  {
    const double rate = declare_parameter<double>("publish_rate_hz", 20.0);
    expected_receiver_ = declare_parameter<int>("receiver_id", -1);
    run_dir_ = declare_parameter<std::string>("run_dir", "");
    result_dir_ = declare_parameter<std::string>("result_dir", "");
    speed_ = declare_parameter<double>("speed", 1.0);
    timeout_ns_ = milliseconds("run_timeout_sec", 3.0) * 1000000;
    if (!std::isfinite(rate) || rate < 0.1 || rate > 1000 ||
      expected_receiver_ < -1 || expected_receiver_ > 255 ||
      !std::isfinite(speed_) || speed_ < 0 || (speed_ > 0 && speed_ < 0.01) || timeout_ns_ <= 0)
    {
      throw std::invalid_argument("invalid localization publish rate, run timeout or replay speed");
    }
    pose_period_ns_ = static_cast<int64_t>(1e9 / rate);
    fixed_ = create_publisher<Fixed>(
      declare_parameter<std::string>("initial_transforms_topic", "initial_relative_transforms"),
      rclcpp::QoS(1).reliable().transient_local());
    current_ = create_publisher<Current>(
      declare_parameter<std::string>("current_poses_topic", "current_relative_poses"), 10);
    diagnostics_ = create_publisher<std_msgs::msg::String>(
      declare_parameter<std::string>("localization_diagnostics_topic", "localization_diagnostics"),
      10);
    if (run_dir_.empty()) {
      input_ = create_subscription<Input>(
        declare_parameter<std::string>("localization_input_topic", "localization_input"),
        rclcpp::QoS(100).reliable(), [this](const Input & message) {receive(message);});
      timer_ = create_wall_timer(std::chrono::nanoseconds(pose_period_ns_), [this]() {tick();});
    }
    RCLCPP_INFO(get_logger(), "Selected localization algorithm: %s", algorithm_.c_str());
  }

  bool is_replay() const {return !run_dir_.empty();}

  void replay()
  {
    const auto archive = read_archived_run(run_dir_);
    begin(archive.uuid, archive.receiver);
    auto directory = std::filesystem::path(result_dir_);
    if (directory.empty()) {
      directory = std::filesystem::path("log/relative_localization_replay") /
        archive.uuid / algorithm_ / new_id();
    }
    replay_output_.emplace(run_dir_, directory, mode_);
    RCLCPP_INFO(get_logger(), "Replay results: %s", replay_output_->directory().c_str());

    const int64_t origin = archive.observations.front().arrival_ns;
    replay_origin_ = origin;
    int64_t next_pose = origin;
    const auto host_origin = Clock::now();
    const auto pace = [&](int64_t time) {
        if (speed_ > 0) {
          const auto seconds = std::chrono::duration<double>((time - origin) / 1e9 / speed_);
          std::this_thread::sleep_until(
            host_origin +
            std::chrono::duration_cast<Clock::duration>(seconds));
        }
      };
    for (const auto & item : archive.observations) {
      while (next_pose < item.arrival_ns && rclcpp::ok()) {
        pace(next_pose);
        publish_current(next_pose);
        next_pose += pose_period_ns_;
      }
      if (!rclcpp::ok()) {break;}
      pace(item.arrival_ns);
      ingest(item, true);
    }
    if (rclcpp::ok()) {
      publish_current(archive.observations.back().arrival_ns);
      end();
    }
    replay_output_->finish();
  }

private:
  int64_t milliseconds(const std::string & name, double initial)
  {
    const auto value = declare_parameter<double>(name, initial);
    if (!std::isfinite(value) || value < 0 || value > 2147483.0) {
      throw std::invalid_argument("invalid duration: " + name);
    }
    return std::llround(value * 1000.0);
  }

  Config configuration()
  {
    Config config;
    config.max_gap_ms = declare_parameter<int>("odom_max_gap_ms", config.max_gap_ms);
    config.wait_ms = declare_parameter<int>("alignment_wait_ms", config.wait_ms);
    config.reset_ms = declare_parameter<int>("clock_reset_threshold_ms", config.reset_ms);
    config.sample_count = declare_parameter<int>("sample_count_per_pair", config.sample_count);
    config.minimum_samples = declare_parameter<int>("min_samples_per_pair", config.minimum_samples);
    config.gnc_iterations = declare_parameter<int>("gnc_iterations", config.gnc_iterations);
    config.min_observability = declare_parameter<double>(
      "min_observability_ratio", config.min_observability);
    config.first_delay_ms = milliseconds("first_solve_delay_sec", 60.0);
    config.period_ms = milliseconds("solve_period_sec", 120.0);
    config.history_ms = milliseconds("history_duration_sec", 0.0);
    return config;
  }

  void begin(const std::string & uuid, int receiver)
  {
    if (uuid == run_uuid_) {return;}
    run_uuid_ = uuid;
    receiver_ = receiver;
    sequence_ = 0;
    clock_invalid_ = false;
    runtime_.reset(uuid, receiver);
    tracker_.reset(receiver);
    publish_fixed({}, {});
  }

  void end()
  {
    if (run_uuid_.empty()) {return;}
    closed_runs_.insert(run_uuid_);
    run_uuid_.clear();
    tracker_.reset(receiver_);
    runtime_.reset("", -1);
    publish_fixed({}, {});
    publish_current(steady_ns());
    receiver_ = -1;
  }

  void receive(const Input & message)
  {
    if (message.run_uuid.empty() || closed_runs_.count(message.run_uuid) ||
      (expected_receiver_ >= 0 && message.receiver_id != expected_receiver_))
    {
      return;
    }
    if (message.kind == Input::END) {
      if (message.run_uuid == run_uuid_) {end();}
      return;
    }
    if (message.kind != Input::BEGIN && message.kind != Input::OBSERVATION) {return;}
    if (message.run_uuid != run_uuid_) {
      if (!run_uuid_.empty() && message.kind != Input::BEGIN) {return;}
      end();
      begin(message.run_uuid, message.receiver_id);
    }
    if (message.receiver_id != receiver_) {return;}
    last_input_ns_ = steady_ns();
    if (message.kind == Input::OBSERVATION && message.receive_seq > sequence_) {
      ingest(observation(message), false);
    }
  }

  void ingest(const Observation & observation, bool replaying)
  {
    sequence_ = observation.sequence;
    if (!runtime_.ingest(observation)) {
      if (!clock_invalid_) {
        clock_invalid_ = true;
        tracker_.reset(receiver_);
        publish_fixed({}, {});
        RCLCPP_ERROR(get_logger(), "Receiver UWB clock reset; start a new experiment");
      }
      return;
    }
    tracker_.ingest(observation, replaying ? observation.arrival_ns : last_input_ns_);
    auto job = runtime_.advance(observation.arrival_ns, !pending_.valid());
    if (!job) {return;}
    if (replaying) {
      complete(job->solve());
    } else {
      pending_run_ = run_uuid_;
      pending_ = std::async(
        std::launch::async, [work = std::move(*job)]() mutable {
          return work.solve();
        });
    }
  }

  void tick()
  {
    const auto now = steady_ns();
    if (!run_uuid_.empty() && (now - last_input_ns_ > timeout_ns_ ||
      input_->get_publisher_count() == 0))
    {
      RCLCPP_WARN(get_logger(), "Experiment input ended: %s", run_uuid_.c_str());
      end();
    }
    if (pending_.valid() &&
      pending_.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
    {
      const auto attempt = pending_.get();
      if (pending_run_ == run_uuid_ && !clock_invalid_) {complete(attempt);}
    }
    if (receiver_ >= 0) {publish_current(now);}
  }

  void complete(const Attempt & attempt)
  {
    const auto id = new_id();
    std_msgs::msg::String message;
    auto report = diagnostics(run_uuid_, id, algorithm_, config_, attempt, mode_);
    report["receiver_id"] = receiver_;
    report["publish_period_ns"] = static_cast<double>(pose_period_ns_);
    message.data = QJsonDocument(report).toJson(QJsonDocument::Compact).toStdString();
    diagnostics_->publish(message);
    if (replay_output_) {replay_output_->write_attempt(message.data);}
    if (!attempt.estimate.transforms.empty()) {
      tracker_.set_solution(attempt.estimate.transforms);
      publish_fixed(id, attempt.estimate.transforms);
    }
    RCLCPP_INFO(
      get_logger(), "%s at %lld ms: %zu peer(s), %.3f ms",
      algorithm_.c_str(), static_cast<long long>(attempt.cutoff),
      attempt.estimate.transforms.size(), attempt.solve_ms);
  }

  void publish_fixed(const std::string & id, const std::map<int, Pose> & transforms)
  {
    Fixed message;
    message.id = static_cast<uint8_t>(receiver_);
    message.solution_id = id;
    for (const auto & [peer, pose] : transforms) {
      auto & element = message.transforms.emplace_back();
      element.id = static_cast<uint8_t>(peer);
      element.status = element.VALID;
      set_position(element.transform.translation, pose.position);
      element.transform.rotation = rotation(pose.orientation);
    }
    fixed_->publish(message);
    solution_id_ = id;
  }

  void publish_current(int64_t now)
  {
    Current message;
    message.id = static_cast<uint8_t>(receiver_);
    message.solution_id = solution_id_;
    for (const auto & result : tracker_.current(now)) {
      auto & peer = message.poses.emplace_back();
      peer.id = static_cast<uint8_t>(result.robot);
      peer.pose.orientation.w = 1.0;
      peer.status = result.status == PoseStatus::valid ? Peer::VALID :
        (result.status == PoseStatus::stale ? Peer::STALE : Peer::WAITING);
      if (peer.status == Peer::VALID) {
        peer.system_time = static_cast<uint32_t>(result.time);
        set_position(peer.pose.position, result.pose.position);
        peer.pose.orientation = rotation(result.pose.orientation);
      }
      if (replay_output_) {
        replay_output_->write_pose(
          now - replay_origin_, solution_id_, receiver_, static_cast<int>(peer.status), result);
      }
    }
    current_->publish(message);
  }

  Config config_;
  std::string algorithm_;
  PoseMode mode_;
  Runtime runtime_;
  PoseTracker tracker_;
  std::string run_dir_, result_dir_, run_uuid_, solution_id_, pending_run_;
  std::unordered_set<std::string> closed_runs_;
  double speed_;
  int receiver_{-1}, expected_receiver_;
  int64_t pose_period_ns_, timeout_ns_, last_input_ns_{0}, sequence_{0}, replay_origin_{0};
  bool clock_invalid_{false};
  std::future<Attempt> pending_;
  std::optional<ReplayOutput> replay_output_;
  rclcpp::Publisher<Fixed>::SharedPtr fixed_;
  rclcpp::Publisher<Current>::SharedPtr current_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diagnostics_;
  rclcpp::Subscription<Input>::SharedPtr input_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace online_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<online_localization::LocalizationNode>();
    if (node->is_replay()) {node->replay();} else {rclcpp::spin(node);}
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("relative_localization"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
