#include "online_se/localization_runtime.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace
{
namespace loc = online_localization;
constexpr int reference = 17;
constexpr int peer = 42;
constexpr double pi = 3.14159265358979323846;

void require(bool value, const char * message)
{
  if (!value) {throw std::runtime_error(message);}
}

Eigen::Quaterniond attitude(double yaw, double pitch, double roll)
{
  return loc::yaw_rotation(yaw) * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
}

loc::Observation sample(
  int id, uint32_t time, const Eigen::Vector3d & xyz, const Eigen::Quaterniond & orientation)
{
  return {id, time, 0, 0, xyz, orientation.coeffs(), {}};
}

void check_tracker(loc::PoseMode mode)
{
  const bool spatial = mode == loc::PoseMode::spatial;
  loc::PoseTracker tracker(250, 3000, 1000, 10000, mode);
  tracker.reset(reference);
  const Eigen::Vector3d first(0.0, 0.0, -1.0);
  const Eigen::Vector3d last(2.0, 4.0, 3.0);
  const Eigen::Vector3d remote(4.0, 1.0, 0.5);
  const auto qa = attitude(pi - 0.2, 0.53, -0.25);
  auto qb = attitude(-pi + 0.2, -0.14, 0.41);
  qb.coeffs() *= -1.0;
  const auto qp = attitude(0.18, 0.32, 0.16);
  const loc::Pose fixed{{2.0, -1.0, spatial ? 2.0 : 0.0}, loc::yaw_rotation(0.4)};
  const double missing = std::numeric_limits<double>::quiet_NaN();
  tracker.set_solution({{peer, fixed}});
  tracker.ingest(
    sample(
      reference, 100, {first.x(), first.y(),
        spatial ? first.z() : missing}, qa), 1);
  tracker.ingest(
    sample(peer, 150, {remote.x(), remote.y(), spatial ? remote.z() : missing}, qp),
    2);
  require(
    tracker.current(3).at(0).status == loc::PoseStatus::waiting,
    "tracking must wait for a common bracket");
  tracker.ingest(sample(reference, 200, {last.x(), last.y(), spatial ? last.z() : missing}, qb), 4);
  const auto actual = tracker.current(4).at(0);
  require(
    actual.time == 150 && actual.status == loc::PoseStatus::valid,
    "expected an aligned pose");

  const Eigen::Quaterniond local_orientation = spatial ? qa.slerp(0.5, qb).normalized() :
    loc::yaw_rotation(-pi);
  const Eigen::Quaterniond remote_orientation = spatial ? qp : loc::yaw_rotation(0.18);
  Eigen::Vector3d local_position = first + 0.5 * (last - first);
  Eigen::Vector3d remote_position = remote;
  if (!spatial) {
    local_position.z() = 0.0;
    remote_position.z() = 0.0;
  }
  const Eigen::Quaterniond inverse = local_orientation.conjugate();
  const Eigen::Vector3d expected = inverse *
    (fixed.position + fixed.orientation * remote_position - local_position);
  const Eigen::Quaterniond expected_q =
    (inverse * fixed.orientation * remote_orientation).normalized();
  require((actual.pose.position - expected).norm() < 1e-12, "incorrect relative position");
  require(
    actual.pose.orientation.angularDistance(expected_q) < 1e-12,
    "incorrect relative orientation");
  require(std::abs(actual.pose.orientation.norm() - 1.0) < 1e-12, "non-unit quaternion");
  if (!spatial) {
    require(
      actual.pose.position.z() == 0.0 && actual.pose.orientation.x() == 0.0 &&
      actual.pose.orientation.y() == 0.0, "planar output gained height or tilt");
  }
  require(
    tracker.current(1000000005).at(0).status == loc::PoseStatus::stale,
    "stale observations were used");
  tracker.reset(reference);
  require(tracker.current(1000000005).empty(), "run reset retained a pose from the previous run");
}

void check_missing_height()
{
  const double missing = std::numeric_limits<double>::quiet_NaN();
  loc::Config config;
  config.wait_ms = 0;
  config.first_delay_ms = 0;
  loc::Runtime planar("huber_bias_v3", config);
  loc::Runtime spatial("v1_huber_graph_3d", config);
  planar.reset("planar", reference);
  spatial.reset("spatial", reference);
  for (int i = 0; i < 20; ++i) {
    auto left = sample(reference, 100 + i * 50, {double(i), 0.0, missing}, loc::Pose{}.orientation);
    auto right = sample(peer, left.time, {0.0, double(i), missing}, loc::Pose{}.orientation);
    left.sequence = 2 * i + 1;
    right.sequence = 2 * i + 2;
    left.ranges.push_back({peer, 4.0, 0.0, 0.0});
    for (auto * runtime : {&planar, &spatial}) {
      require(runtime->ingest(left) && runtime->ingest(right), "unexpected clock reset");
    }
  }
  const auto planar_job = planar.advance(0);
  require(
    planar_job && planar_job->pairs.at(0).samples.size() == 20,
    "planar samples with missing height were rejected");
  require(
    planar_job->pairs.at(0).samples.at(0).a.z() == 0.0,
    "planar snapshot has nonzero height");
  require(!spatial.advance(0), "invalid heights reached the spatial estimator");
}
}  // namespace

int main()
{
  check_tracker(loc::PoseMode::planar);
  check_tracker(loc::PoseMode::spatial);
  check_missing_height();
}
