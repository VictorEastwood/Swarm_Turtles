#include "online_se/online_se.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace loc = online_localization;

namespace
{
constexpr double tolerance = 1e-5;

const std::map<int, loc::Pose> world_frames{
  {4, {{3.6, -2.5, 1.9}, loc::yaw_rotation(1.92)}},
  {33, {{-0.5, 2.1, 0.6}, loc::yaw_rotation(0.35)}},
  {87, {{-2.8, 3.3, -2.4}, loc::yaw_rotation(-1.78)}},
  {125, {{4.5, -5.7, 1.8}, loc::yaw_rotation(-0.40)}},
  {142, {{-1.0, -1.0, 1.8}, loc::yaw_rotation(-0.40)}},
  {191, {{10.0, -2.1, 7.2}, loc::yaw_rotation(1.50)}},
  {231, {{-4.0, 6.2, 2.5}, loc::yaw_rotation(-0.90)}}};

void require(bool condition, const char * message)
{
  if (!condition) {throw std::runtime_error(message);}
}

Eigen::Vector3d local_track(int robot, double time)
{
  const double phase = 0.1 * static_cast<double>(robot % 17);
  return {
    5.0 * std::sin((0.37 + 0.18 * phase) * time + phase) + 0.16 * time,
    4.0 * std::cos((0.61 - 0.21 * phase) * time + 2.0 * phase) - 0.11 * time,
    2.5 * std::sin((0.73 - 0.30 * phase) * time - phase) +
    std::cos((0.83 + 0.07 * phase) * time)};
}

Eigen::Vector3d point(const loc::Pose & transform, const Eigen::Vector3d & local)
{
  return transform.position + transform.orientation * local;
}

enum class Motion {spatial, planar, stationary};

loc::PairSamples observe(
  loc::Pair edge, Motion motion, double range_bias = 0.0, std::size_t sample_count = 140,
  std::size_t planar_prefix = 0)
{
  loc::PairSamples result{edge, sample_count, {}};
  for (std::size_t i = 0; i < result.available; ++i) {
    auto a = local_track(edge.first, 0.16 * i);
    auto b = local_track(edge.second, 0.16 * i);
    if (motion == Motion::planar || i < planar_prefix) {a.z() = b.z() = 0.0;}
    if (motion == Motion::spatial && planar_prefix > 0 && i >= planar_prefix) {
      const double transition_time = 0.16 * planar_prefix;
      a.z() -= local_track(edge.first, transition_time).z();
      b.z() -= local_track(edge.second, transition_time).z();
    }
    if (motion == Motion::stationary) {a.setZero(); b.setZero();}
    const double distance = (point(world_frames.at(edge.first), a) -
      point(world_frames.at(edge.second), b)).norm() + range_bias;
    result.samples.push_back({a, b, distance, static_cast<int64_t>(i) * 160});
  }
  return result;
}

loc::Estimate solve(
  int reference, const std::vector<loc::PairSamples> & pairs,
  const char * algorithm = "v1_huber_graph_3d")
{
  auto estimator = loc::make_estimator(algorithm, {});
  estimator->reset("test", reference);
  return estimator->estimate(pairs.front().samples.back().time, pairs);
}

void verify(
  int reference, const loc::Estimate & estimate, const std::vector<int> & peers,
  double position_tolerance = tolerance, double yaw_tolerance = tolerance,
  double heldout_tolerance = tolerance)
{
  require(estimate.status == "accepted", "observable fixture did not produce an accepted estimate");
  require(estimate.transforms.size() == peers.size(), "incorrect reachable peer count");
  const auto & local = world_frames.at(reference);
  const auto inverse = local.orientation.conjugate();
  for (const int peer : peers) {
    const auto & transform = estimate.transforms.at(peer);
    const auto & world = world_frames.at(peer);
    const loc::Pose expected{inverse * (world.position - local.position),
      inverse * world.orientation};
    require(
      (transform.position - expected.position).norm() < position_tolerance,
      "fixed XYZ is incorrect");
    require(
      transform.orientation.angularDistance(
        expected.orientation) < yaw_tolerance, "fixed yaw is incorrect");
    for (const double time : {36.4, 40.0, 42.3}) {
      const auto a = local_track(reference, time);
      const auto b = local_track(peer, time);
      const Eigen::Vector3d actual = point(transform, b) - a;
      const Eigen::Vector3d truth = inverse * (point(world, b) - point(local, a));
      require(
        (actual - truth).norm() < heldout_tolerance, "held-out relative position is incorrect");
    }
  }
}
}  // namespace

int main()
{
  const auto two = solve(33, {observe({4, 33}, Motion::spatial)});
  verify(33, two, {4});
  require(
    two.pairs.size() == 1 && two.pairs.front().status == "valid", "two-robot edge was rejected");

  std::vector<loc::PairSamples> four;
  for (const auto & edge : {loc::Pair{4, 33}, {4, 87}, {87, 125}, {33, 125}, {191, 231}}) {
    four.push_back(observe(edge, Motion::spatial));
  }
  const auto network = solve(33, four);
  verify(33, network, {4, 87, 125});
  require(network.pairs.size() == four.size(), "edge diagnostics dropped the disconnected edge");

  const auto planar = solve(87, {observe({4, 87}, Motion::planar)});
  require(
    planar.transforms.empty() && planar.status == "ambiguous",
    "planar vertical mirror must abstain");
  require(
    planar.pairs.front().fit && planar.pairs.front().fit->ambiguous,
    "planar vertical mirror must appear in pair diagnostics");

  const auto stationary = solve(33, {observe({4, 33}, Motion::stationary)});
  require(
    stationary.transforms.empty() && stationary.pairs.front().status == "unobservable",
    "stationary range is geometrically unobservable");

  constexpr const char * v2 = "v2_huber_graph_3d";
  constexpr std::size_t continuous_samples = 220;
  const auto biased_pair = solve(
    33, {observe({4, 33}, Motion::spatial, 0.43, continuous_samples)}, v2);
  verify(33, biased_pair, {4}, 0.10, 0.02, 0.15);
  require(biased_pair.link_bias_refinement_applied, "V2 did not fit the range offset");

  const std::vector<loc::PairSamples> biased_graph{
    observe({4, 33}, Motion::spatial, 0.21, continuous_samples),
    observe({4, 87}, Motion::spatial, 0.48, continuous_samples),
    observe({87, 142}, Motion::spatial, 0.32, continuous_samples),
    observe({33, 142}, Motion::spatial, 0.36, continuous_samples),
    observe({191, 231}, Motion::spatial, 0.19, continuous_samples)};
  const auto biased_network = solve(33, biased_graph, v2);
  verify(33, biased_network, {4, 87, 142}, 0.10, 0.02, 0.15);
  require(
    biased_network.pairs.size() == biased_graph.size(),
    "V2 dropped a disconnected edge diagnostic");

  // The same estimator sees horizontal motion first and later receives
  // independent vertical motion on top of the original horizontal motion.
  auto v2_estimator = loc::make_estimator(v2, {});
  v2_estimator->reset("continuous", 87);
  constexpr std::size_t planar_prefix = 62;
  const auto gaining_height = observe(
    {4, 87}, Motion::spatial, 0.33, continuous_samples, planar_prefix);
  auto initial = gaining_height;
  initial.available = planar_prefix;
  initial.samples.resize(initial.available);
  const auto mirror = v2_estimator->estimate(initial.samples.back().time, {initial});
  require(
    mirror.transforms.empty() && mirror.status == "height_unconfirmed",
    "V2 must abstain from publishing an exact mirror despite horizontal motion");
  const auto with_height = v2_estimator->estimate(
    gaining_height.samples.back().time, {gaining_height});
  verify(87, with_height, {4}, 0.10, 0.02, 0.15);
  std::cout <<
    "3D V1/V2: variable graph size, disconnected links, offsets and height ambiguity passed\n";
}
