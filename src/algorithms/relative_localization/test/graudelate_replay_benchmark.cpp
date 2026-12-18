#include "io/online_storage.hpp"

#define online_localization graudelate_localization
#include GRAUDELATE_SE2_HEADER
#undef online_localization
#include "release_gate.hpp"

#include <QJsonArray>
#include <QJsonDocument>

#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string_view>

namespace
{
namespace current = online_localization;
namespace candidate = graudelate_localization;
using Clock = std::chrono::steady_clock;

void require(bool condition, const char * message)
{
  if (!condition) {throw std::runtime_error(message);}
}

void check_components()
{
  std::vector<candidate::RangeSample> mirrored;
  for (int i = 0; i < 100; ++i) {
    const double t = i * 0.1;
    const Eigen::Vector2d a(t, 0.0), b(t + 2.0 * std::sin(t), 0.0);
    const auto projected = candidate::compose({{2.0, 3.0}, 0.7}, {b, 0.0});
    mirrored.push_back({a, b, (a - projected.position).norm()});
  }
  const auto fit = candidate::fit_basic_least_squares(mirrored);
  require(fit && fit->ambiguous, "mirror fixture must report equivalent distinct fits");

  release_gate::State gate;
  gate.reset(0);
  require(!gate.record_solve_attempt(25000), "gate solved before warm-up");
  require(gate.record_solve_attempt(30000), "gate missed its first solve");
  const release_gate::Score low_quality{{1, 20000}, 2.0, false, false};
  const auto early = gate.evaluate({55000, 60000, 50000, true, low_quality, {}, {}});
  require(
    early.reason == release_gate::Reason::first_quality_rejected && !early.publication,
    "normal first release must enforce the quality check");
  const auto fallback = gate.evaluate({85000, 90000, 80000, true, {}, low_quality, {}});
  require(
    fallback.reason == release_gate::Reason::fallback_first_publish && fallback.publication,
    "default fallback may publish a low-quality eligible candidate at 90 seconds");

  gate.reset(0);
  const release_gate::Score good{{2, 50000}, 0.4, true, false};
  const auto overlap = gate.evaluate({50000, 55000, 45000, true, good, {}, {}});
  require(!gate.best() && !overlap.publication, "fit time may not overlap its scoring window");
  const auto first = gate.evaluate({55000, 60000, 50000, true, good, {}, {}});
  require(!first.publication && first.confirmations == 1, "first release must be confirmed twice");
  const auto second = gate.evaluate({60000, 65000, 55000, true, {}, good, {}});
  require(
    second.reason == release_gate::Reason::published && second.publication,
    "consecutive confirmation should publish the eligible candidate");
}

current::Pose spatial_pose(const candidate::Se2 & pose)
{
  return {{pose.position.x(), pose.position.y(), 0.0}, current::yaw_rotation(pose.yaw)};
}

current::Estimate estimate_candidate(
  int reference, const std::vector<current::PairSamples> & pairs,
  double min_observability, bool joint, bool require_both_peers)
{
  current::Estimate result;
  std::vector<candidate::PairEdge> edges;
  for (const auto & pair : pairs) {
    current::PairResult row{
      pair.robots, pair.available, pair.samples.size(), {}, "insufficient_samples"};
    if (!pair.samples.empty()) {
      std::vector<candidate::RangeSample> input;
      input.reserve(pair.samples.size());
      for (const auto & sample : pair.samples) {
        input.push_back({sample.a.head<2>(), sample.b.head<2>(), sample.distance});
      }
      const auto fit = candidate::fit_basic_least_squares(input);
      row.status = "nonfinite_fit";
      if (fit) {
        row.fit = current::PairFit{
          spatial_pose(fit->b_to_a), fit->rmse_m, fit->observability_ratio,
          fit->ambiguous};
        row.status = fit->ambiguous ? "ambiguous" : "unobservable";
        if (!fit->ambiguous && fit->observability_ratio >= min_observability) {
          row.status = "valid";
          edges.push_back(
            {
              pair.robots.first, pair.robots.second, *fit,
              joint ? std::move(input) : std::vector<candidate::RangeSample>{}});
        }
      }
    }
    result.pairs.push_back(std::move(row));
  }
  // The deployed shadow solver uses tree mode and requires both peers.
  const auto transforms = candidate::reference_transforms(reference, std::move(edges));
  if (!require_both_peers || transforms.size() == 2) {
    for (const auto & [peer, pose] : transforms) {
      result.transforms.emplace(peer, spatial_pose(pose));
    }
  }
  return result;
}

void require_same_estimate(const current::Estimate & actual, const current::Estimate & expected)
{
  const auto same_pose = [](const current::Pose & a, const current::Pose & b) {
      const double yaw_delta =
        current::yaw_from_quaternion(a.orientation) - current::yaw_from_quaternion(b.orientation);
      return (a.position - b.position).norm() <= 1e-10 &&
             std::abs(current::wrap_angle(yaw_delta)) <= 1e-10;
    };
  require(actual.transforms.size() == expected.transforms.size(), "v2 peer count diverged");
  for (const auto & [peer, transform] : actual.transforms) {
    const auto it = expected.transforms.find(peer);
    require(
      it != expected.transforms.end() && same_pose(transform, it->second),
      "v2 transform diverged from Graudelate's tree");
  }
  require(actual.pairs.size() == expected.pairs.size(), "v2 pair count diverged");
  for (std::size_t i = 0; i < actual.pairs.size(); ++i) {
    const auto & a = actual.pairs[i];
    const auto & b = expected.pairs[i];
    require(
      a.robots == b.robots && a.status == b.status && bool(a.fit) == bool(b.fit),
      "v2 pair decision diverged from Graudelate's solver");
    if (a.fit) {
      require(
        same_pose(a.fit->b_to_a, b.fit->b_to_a) &&
        std::abs(a.fit->rmse_m - b.fit->rmse_m) <= 1e-10 &&
        std::abs(a.fit->observability_ratio - b.fit->observability_ratio) <= 1e-10 &&
        a.fit->ambiguous == b.fit->ambiguous, "v2 pair fit diverged from Graudelate's solver");
    }
  }
}

struct Output
{
  Output(
    const std::filesystem::path & root, std::string method, int receiver,
    const current::Config & cfg)
  : name(std::move(method)), tracker(cfg.max_gap_ms, 3000, 1000, cfg.reset_ms)
  {
    const auto dir = root / name;
    require(std::filesystem::create_directories(dir), "output directory already exists");
    reports.open(dir / "localization_attempts.jsonl");
    poses.open(dir / "current_relative_poses.csv");
    require(reports && poses, "cannot open benchmark output");
    poses << "solution_id,receiver_id,peer_id,status,system_time_ms,x,y,yaw\n";
    poses << std::setprecision(17);
    tracker.reset(receiver);
  }

  void publish_attempt(
    const current::Attempt & attempt, std::size_t number,
    const current::ArchivedRun & archive, const current::Config & cfg)
  {
    const auto id = std::to_string(number);
    const auto json = current::diagnostics(archive.uuid, id, name, cfg, attempt);
    reports << QJsonDocument(json).toJson(QJsonDocument::Compact).constData() << '\n';
    if (!attempt.estimate.transforms.empty()) {
      tracker.set_solution(attempt.estimate.transforms);
      solution_id = id;
    }
  }

  void publish_pose(int64_t arrival_ns, int receiver)
  {
    for (const auto & pose : tracker.current(arrival_ns)) {
      if (pose.status != current::PoseStatus::valid) {continue;}
      poses << solution_id << ',' << receiver << ',' << pose.robot << ",1," << pose.time << ','
            << pose.pose.position.x() << ',' << pose.pose.position.y() << ','
            << current::yaw_from_quaternion(pose.pose.orientation) << '\n';
    }
  }

  std::string name, solution_id;
  current::PoseTracker tracker;
  std::ofstream reports, poses;
};

void replay(const std::filesystem::path & input, const std::filesystem::path & output, int budget)
{
  const auto archive = current::read_archived_run(input);
  require(!archive.observations.empty(), "empty archive");
  current::Config cfg;
  cfg.sample_count = budget;
  current::Runtime runtime("basic_ls_v1", cfg);
  runtime.reset(archive.uuid, archive.receiver);
  const auto gnc = current::make_estimator("two_stage_gnc_v1", cfg);
  gnc->reset(archive.uuid, archive.receiver);
  const auto v2 = current::make_estimator("huber_tree_v2", cfg);
  v2->reset(archive.uuid, archive.receiver);
  std::array<Output, 5> results{{
    {output, "basic_ls_v1", archive.receiver, cfg},
    {output, "two_stage_gnc_v1", archive.receiver, cfg},
    {output, "graudelate_tree", archive.receiver, cfg},
    {output, "graudelate_joint", archive.receiver, cfg},
    {output, "graudelate_tree_allow_partial", archive.receiver, cfg}
  }};
  auto next_pose = archive.observations.front().arrival_ns;
  std::size_t number = 0;
  constexpr int64_t pose_period_ns = 50000000;
  for (const auto & item : archive.observations) {
    while (next_pose < item.arrival_ns) {
      for (auto & result : results) {
        result.publish_pose(next_pose, archive.receiver);
      }
      next_pose += pose_period_ns;
    }
    if (!runtime.ingest(item)) {
      for (auto & result : results) {
        result.tracker.reset(archive.receiver);
      }
      break;
    }
    for (auto & result : results) {
      result.tracker.ingest(item, item.arrival_ns);
    }
    auto job = runtime.advance(item.arrival_ns);
    if (!job) {continue;}
    const auto metadata = job->attempt;
    ++number;
    results[0].publish_attempt(job->solve(), number, archive, cfg);
    for (std::size_t i = 1; i < results.size(); ++i) {
      auto attempt = metadata;
      const auto started = Clock::now();
      attempt.estimate = i == 1 ? gnc->estimate(attempt.cutoff, job->pairs) :
        estimate_candidate(archive.receiver, job->pairs, cfg.min_observability, i == 3, i != 4);
      attempt.solve_ms = std::chrono::duration<double, std::milli>(Clock::now() - started).count();
      if (i == results.size() - 1) {
        require_same_estimate(v2->estimate(attempt.cutoff, job->pairs), attempt.estimate);
      }
      results[i].publish_attempt(attempt, number, archive, cfg);
    }
  }
  require(number > 0, "archive never reached a solve");
  for (auto & result : results) {
    result.publish_pose(archive.observations.back().arrival_ns, archive.receiver);
    result.reports.flush();
    result.poses.flush();
    require(result.reports && result.poses, "failed writing benchmark output");
  }
}

enum class Stress
{
  clean, noise, first_outlier, spikes, burst, biased_edge, missing_edge,
  disconnected, drift, vertical, mirrored, stationary
};

struct SyntheticTrack
{
  std::array<current::Pose, 3> global_from_local;
  Stress stress;

  Eigen::Vector2d local(int id, double t) const
  {
    if (stress == Stress::stationary) {return {0.0, 0.0};}
    if (stress == Stress::mirrored) {
      return {0.2 * t + 1.7 * std::sin(0.13 * (id + 1) * t), 0.0};
    }
    return {
      0.20 * t + (id + 3) * std::sin(0.19 * (id + 1) * t + id),
      0.07 * id * t + (6 - id) * std::cos(0.17 * (id + 1) * t + 0.3 * id)};
  }

  Eigen::Vector2d project(int id, const Eigen::Vector2d & position) const
  {
    const auto & frame = global_from_local.at(id - 1);
    const Eigen::Vector3d projected = frame.position + frame.orientation *
      Eigen::Vector3d(position.x(), position.y(), 0.0);
    return projected.head<2>();
  }

  Eigen::Vector2d observed(int id, double t) const
  {
    Eigen::Vector2d point = local(id, t);
    if (stress == Stress::drift && id != 1) {
      point += Eigen::Vector2d(0.0012 * t * t * (id - 1), -0.0008 * t * t);
    }
    return point;
  }

  double height(int id, double t) const
  {
    return stress == Stress::vertical ? (id - 1) * (1.2 + 0.4 * std::sin(0.2 * t)) : 0.0;
  }
};

std::vector<current::PairSamples> synthetic_samples(
  const SyntheticTrack & track, std::mt19937 & random)
{
  std::uniform_real_distribution<double> draw(0.0, 1.0);
  std::normal_distribution<double> noise(0.0, 0.04);
  std::vector<current::PairSamples> pairs;
  for (const auto & [a, b] : {current::Pair{1, 2}, {1, 3}, {2, 3}}) {
    if ((track.stress == Stress::missing_edge && a == 1 && b == 3) ||
      (track.stress == Stress::disconnected && b == 3))
    {
      continue;
    }
    current::PairSamples pair{{a, b}, 0, {}};
    for (int i = 0; i <= 200; ++i) {
      const double t = i * 0.2;
      const auto pa = track.local(a, t), pb = track.local(b, t);
      const double planar = (track.project(a, pa) - track.project(b, pb)).norm();
      double range = std::hypot(planar, track.height(a, t) - track.height(b, t));
      if (track.stress != Stress::clean && track.stress != Stress::mirrored &&
        track.stress != Stress::stationary)
      {
        range += noise(random);
      }
      if ((track.stress == Stress::first_outlier && i == 0) ||
        (track.stress == Stress::spikes && draw(random) < 0.10) ||
        (track.stress == Stress::burst && i >= 100 && i < 145) ||
        (track.stress == Stress::biased_edge && a == 2))
      {
        range += 2.0 + 2.0 * draw(random);
      }
      const auto observed_a = track.observed(a, t);
      const auto observed_b = track.observed(b, t);
      pair.samples.push_back(
        {
          {observed_a.x(), observed_a.y(), track.height(a, t)},
          {observed_b.x(), observed_b.y(), track.height(b, t)}, std::max(range, 0.01)});
    }
    pair.available = pair.samples.size();
    pairs.push_back(std::move(pair));
  }
  return pairs;
}

QJsonObject synthetic_error(
  const SyntheticTrack & track, const current::Estimate & estimate)
{
  double position_square = 0.0, yaw_square = 0.0;
  int count = 0;
  for (const auto & [id, pose] : estimate.transforms) {
    const auto & truth = track.global_from_local.at(id - 1);
    const double yaw_delta = current::yaw_from_quaternion(pose.orientation) -
      current::yaw_from_quaternion(truth.orientation);
    const double yaw_error = current::wrap_angle(yaw_delta) * 180.0 / std::acos(-1.0);
    yaw_square += yaw_error * yaw_error;
    for (int i = 201; i <= 300; ++i) {
      const double t = i * 0.2;
      const auto observed = track.observed(id, t);
      const Eigen::Vector3d aligned = pose.position + pose.orientation *
        Eigen::Vector3d(observed.x(), observed.y(), 0.0);
      position_square += (aligned.head<2>() - track.project(id, track.local(id, t))).squaredNorm();
      ++count;
    }
  }
  QJsonObject result{{"peers", static_cast<int>(estimate.transforms.size())}};
  if (count) {
    result["future_xy_rmse_m"] = std::sqrt(position_square / count);
    result["yaw_rmse_deg"] = std::sqrt(yaw_square / estimate.transforms.size());
  }
  return result;
}

void synthetic(const std::filesystem::path & output)
{
  const std::array<std::pair<const char *, Stress>, 12> scenarios{{
    {"clean", Stress::clean}, {"40mm_noise", Stress::noise},
    {"first_sample_outlier", Stress::first_outlier}, {"10pct_spikes", Stress::spikes},
    {"range_burst", Stress::burst}, {"biased_edge", Stress::biased_edge},
    {"missing_edge", Stress::missing_edge}, {"disconnected", Stress::disconnected},
    {"odometry_drift", Stress::drift}, {"vertical_separation", Stress::vertical},
    {"mirror", Stress::mirrored}, {"stationary", Stress::stationary}
  }};
  constexpr int trials = 24;
  const current::Config cfg;
  auto basic = current::make_estimator("basic_ls_v1", cfg);
  auto gnc = current::make_estimator("two_stage_gnc_v1", cfg);
  auto v2 = current::make_estimator("huber_tree_v2", cfg);
  std::ofstream file(output);
  require(bool(file), "cannot write synthetic results");
  for (const auto & [name, stress] : scenarios) {
    for (int seed = 0; seed < trials; ++seed) {
      std::mt19937 random(2718 + seed);
      std::uniform_real_distribution<double> draw(-1.0, 1.0);
      const auto make_pose = [&]() -> current::Pose {
          return {{4.0 * draw(random), 4.0 * draw(random), 0.0},
          current::yaw_rotation(1.2 * draw(random))};
        };
      const SyntheticTrack track{{current::Pose{}, make_pose(), make_pose()}, stress};
      auto pairs = synthetic_samples(track, random);
      basic->reset("synthetic", 1);
      gnc->reset("synthetic", 1);
      v2->reset("synthetic", 1);
      const auto record = [&](const char * method, auto solve) {
          const auto begin = Clock::now();
          const auto estimate = solve();
          const double time =
            std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
          auto result = synthetic_error(track, estimate);
          result["scenario"] = name;
          result["seed"] = seed;
          result["method"] = method;
          result["solve_ms"] = time;
          file << QJsonDocument(result).toJson(QJsonDocument::Compact).constData() << '\n';
        };
      record("basic_ls_v1", [&]() {return basic->estimate(40000, pairs);});
      record("two_stage_gnc_v1", [&]() {return gnc->estimate(40000, pairs);});
      record(
        "graudelate_tree", [&]() {
          return estimate_candidate(1, pairs, cfg.min_observability, false, true);
        });
      record(
        "graudelate_joint", [&]() {
          return estimate_candidate(1, pairs, cfg.min_observability, true, true);
        });
      record(
        "graudelate_tree_allow_partial", [&]() {
          return v2->estimate(40000, pairs);
        });
      require_same_estimate(
        v2->estimate(40000, pairs),
        estimate_candidate(1, pairs, cfg.min_observability, false, false));
    }
  }
  file.flush();
  require(bool(file), "failed writing synthetic results");
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    check_components();
    require(
      argc == 3 || argc == 4,
      "usage: benchmark INPUT_RUN OUTPUT [BUDGET] or benchmark --synthetic OUTPUT");
    if (std::string_view(argv[1]) == "--synthetic") {
      synthetic(argv[2]);
    } else {
      const int budget = argc == 4 ? std::stoi(argv[3]) : current::Config{}.sample_count;
      require(budget >= 20, "sample budget must be at least 20");
      replay(argv[1], argv[2], budget);
    }
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
