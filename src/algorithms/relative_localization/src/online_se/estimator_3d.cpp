#include "online_se.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/QR>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <set>
#include <tuple>

namespace online_localization
{
namespace
{
constexpr int state_size = 4;  // x, y, z and yaw in the reference odometry frame.
constexpr int yaw_grid_size = 360;
constexpr double pi = 3.14159265358979323846;
constexpr double branch_score_gap_m = 0.010;
constexpr double branch_position_separation_m = 0.50;
constexpr double branch_yaw_separation_rad = 10.0 * pi / 180.0;
constexpr double height_separation_m = 0.30;
constexpr double max_link_bias_m = 1.50;
constexpr double bias_shrinkage = 0.015;
constexpr int validation_blocks = 3;
constexpr int training_block = -1;
constexpr std::size_t pair_alternatives = 4;
constexpr std::size_t tree_substitutions = 8;
constexpr std::size_t alternate_trees = 6;
constexpr std::size_t graph_starts = 12;

using States = std::map<int, Pose>;
using StateVector = Eigen::VectorXd;
using Block = Eigen::Matrix<double, state_size, 1>;

struct TimeBlocks
{
  int64_t first, last;

  // Reserve every third contiguous interval across a shared UWB timeline.
  int validation_index(int64_t time) const
  {
    constexpr int blocks = 3 * validation_blocks;
    const double fraction = std::clamp(
      (static_cast<double>(time) - first) / (static_cast<double>(last) - first), 0.0, 1.0);
    const int index = std::min(static_cast<int>(fraction * blocks), blocks - 1);
    return index % 3 == 2 ? index / 3 : training_block;
  }
};

struct Candidate
{
  StateVector state;
  double score;
  double rmse;
  double observability;
};

struct Seed
{
  StateVector state;
  double cost;
};

struct NormalEquations
{
  explicit NormalEquations(Eigen::Index dimension)
  : hessian(Eigen::MatrixXd::Zero(dimension, dimension)),
    gradient(StateVector::Zero(dimension)) {}

  Eigen::MatrixXd hessian;
  StateVector gradient;
};

struct RangeCost
{
  double robust{0.0};
  double squared{0.0};
};

bool finite(const RangeSample & sample)
{
  return sample.a.allFinite() && sample.b.allFinite() &&
         std::isfinite(sample.distance) && sample.distance > 0.0;
}

bool distinct(
  const StateVector & lhs, const StateVector & rhs, Eigen::Index pose_size,
  double position_m, double yaw_rad)
{
  for (Eigen::Index offset = 0; offset < pose_size; offset += state_size) {
    if ((lhs.segment<3>(offset) - rhs.segment<3>(offset)).norm() >= position_m ||
      std::abs(wrap_angle(lhs[offset + 3] - rhs[offset + 3])) >= yaw_rad)
    {
      return true;
    }
  }
  return false;
}

bool distinct_height(const StateVector & lhs, const StateVector & rhs, Eigen::Index pose_size)
{
  for (Eigen::Index z = 2; z < pose_size; z += state_size) {
    if (std::abs(lhs[z] - rhs[z]) >= height_separation_m) {return true;}
  }
  return false;
}

// Each odometry track is centered at its sampled mean. The solver holds the
// reference at the origin of the centered reference frame, then restores the
// original origins when it exports the fixed transforms.
class RangeProblem
{
public:
  RangeProblem(
    int reference, const std::vector<const PairSamples *> & pairs,
    bool link_bias = false, const TimeBlocks * blocks = nullptr)
  : link_bias_(link_bias)
  {
    std::set<int> peers;
    for (const auto * pair : pairs) {
      peers.insert(pair->robots.first);
      peers.insert(pair->robots.second);
    }
    peers.erase(reference);
    ids_.push_back(reference);
    ids_.insert(ids_.end(), peers.begin(), peers.end());
    for (std::size_t i = 0; i < ids_.size(); ++i) {indices_.emplace(ids_[i], i);}

    centers_.resize(ids_.size(), Eigen::Vector3d::Zero());
    std::vector<std::size_t> counts(ids_.size(), 0);
    for (const auto * pair : pairs) {
      const auto a = indices_.at(pair->robots.first);
      const auto b = indices_.at(pair->robots.second);
      for (const auto & sample : pair->samples) {
        if (blocks && blocks->validation_index(sample.time) != training_block) {continue;}
        centers_[a] += sample.a;
        centers_[b] += sample.b;
        ++counts[a];
        ++counts[b];
        ++sample_count_;
      }
    }
    for (std::size_t i = 0; i < ids_.size(); ++i) {centers_[i] /= counts[i];}
    for (const auto * pair : pairs) {
      const auto a = indices_.at(pair->robots.first);
      const auto b = indices_.at(pair->robots.second);
      auto & edge = edges_.emplace_back(Edge{a, b, {}, {}});
      edge.samples.reserve(pair->samples.size());
      for (const auto & sample : pair->samples) {
        const RangeSample centered{sample.a - centers_[a], sample.b - centers_[b], sample.distance};
        const int block = blocks ? blocks->validation_index(sample.time) : training_block;
        if (block == training_block) {
          edge.samples.push_back(centered);
        } else {
          edge.holdouts[block].push_back(centered);
        }
      }
    }
  }

  Eigen::Index pose_size() const {return state_size * (ids_.size() - 1);}
  Eigen::Index bias_size() const {return link_bias_ ? edges_.size() : 0;}

  StateVector pack(const States & transforms) const
  {
    StateVector state = StateVector::Zero(pose_size() + bias_size());
    for (std::size_t i = 1; i < ids_.size(); ++i) {
      const auto & pose = transforms.at(ids_[i]);
      const Eigen::Index offset = state_size * (i - 1);
      state.segment<3>(offset) = pose.position + pose.orientation * centers_[i] - centers_.front();
      state[offset + 3] = yaw_from_quaternion(pose.orientation);
    }
    return state;
  }

  States unpack(const StateVector & state) const
  {
    States poses;
    for (std::size_t i = 1; i < ids_.size(); ++i) {
      const Eigen::Index offset = state_size * (i - 1);
      const auto rotation = yaw_rotation(wrap_angle(state[offset + 3]));
      poses.emplace(
        ids_[i], Pose{
            state.segment<3>(offset) + centers_.front() - rotation * centers_[i], rotation});
    }
    return poses;
  }

  const std::vector<RangeSample> & pair_samples() const {return edges_.front().samples;}

  StateVector pair_state(const Block & pose) const
  {
    StateVector state = StateVector::Zero(pose_size() + bias_size());
    state.head<state_size>() = pose;
    return state;
  }

  RangeCost evaluate(
    const StateVector & state, NormalEquations * normal = nullptr, bool huber = true,
    int block = training_block, const std::vector<bool> * selected_edges = nullptr) const
  {
    std::vector<Eigen::Vector3d> translations{Eigen::Vector3d::Zero()};
    std::vector<Eigen::Matrix3d> rotations{Eigen::Matrix3d::Identity()};
    translations.reserve(ids_.size());
    rotations.reserve(ids_.size());
    for (Eigen::Index offset = 0; offset < pose_size(); offset += state_size) {
      translations.push_back(state.segment<3>(offset));
      rotations.push_back(yaw_rotation(state[offset + 3]).toRotationMatrix());
    }

    RangeCost cost;
    for (std::size_t i = 0; i < edges_.size(); ++i) {
      if (selected_edges && !(*selected_edges)[i]) {continue;}
      const auto & edge = edges_[i];
      const Eigen::Index a = state_size * static_cast<Eigen::Index>(edge.a) - state_size;
      const Eigen::Index b = state_size * static_cast<Eigen::Index>(edge.b) - state_size;
      const Eigen::Index bias_index = pose_size() + i;
      const double bias = link_bias_ ? state[bias_index] : 0.0;
      const Eigen::Vector3d baseline = translations[edge.a] - translations[edge.b];
      const auto & samples = block == training_block ? edge.samples : edge.holdouts[block];
      for (const auto & sample : samples) {
        const Eigen::Vector3d left = rotations[edge.a] * sample.a;
        const Eigen::Vector3d right = rotations[edge.b] * sample.b;
        const Eigen::Vector3d difference = baseline + left - right;
        const double distance = difference.norm();
        const double residual = distance + bias - sample.distance;
        cost.robust += huber_loss(residual);
        cost.squared += residual * residual;
        if (!normal) {continue;}
        const double weight = huber ? huber_weight(residual) : 1.0;
        if (link_bias_) {
          normal->gradient[bias_index] += weight * residual;
          normal->hessian(bias_index, bias_index) += weight;
        }
        if (distance <= 1e-12) {continue;}
        const Eigen::Vector3d unit = difference / distance;
        Block left_jacobian, right_jacobian;
        left_jacobian << unit, unit.y() * left.x() - unit.x() * left.y();
        right_jacobian << -unit, unit.x() * right.y() - unit.y() * right.x();
        add_block(*normal, a, left_jacobian, weight, residual);
        add_block(*normal, b, right_jacobian, weight, residual);
        if (link_bias_) {
          add_bias_cross(*normal, a, bias_index, weight * left_jacobian);
          add_bias_cross(*normal, b, bias_index, weight * right_jacobian);
        }
        if (a >= 0 && b >= 0) {
          const Eigen::Matrix4d cross = weight * left_jacobian * right_jacobian.transpose();
          normal->hessian.block<state_size, state_size>(a, b) += cross;
          normal->hessian.block<state_size, state_size>(b, a) += cross.transpose();
        }
      }
    }
    // The zero-centred Huber prior limits the impact of poorly identified biases.
    // Validation and the data information matrix use range residuals alone.
    if (link_bias_ && huber && block == training_block) {
      const double scale = std::sqrt(sample_count_ * bias_shrinkage);
      for (Eigen::Index i = pose_size(); i < state.size(); ++i) {
        const double residual = scale * state[i];
        cost.robust += huber_loss(residual);
        if (normal) {
          const double weight = huber_weight(residual);
          normal->gradient[i] += scale * weight * residual;
          normal->hessian(i, i) += scale * scale * weight;
        }
      }
    }
    return cost;
  }

  std::optional<Candidate> refine(StateVector state) const
  {
    double lambda = 1e-4;
    for (int iteration = 0; iteration < 80; ++iteration) {
      NormalEquations normal(state.size());
      const double cost = evaluate(state, &normal).robust;
      if (!std::isfinite(cost) || !normal.hessian.allFinite() || !normal.gradient.allFinite()) {
        return {};
      }
      for (Eigen::Index i = pose_size(); i < state.size(); ++i) {
        if ((state[i] <= 0.0 && normal.gradient[i] > 0.0) ||
          (state[i] >= max_link_bias_m && normal.gradient[i] < 0.0))
        {
          normal.gradient[i] = 0.0;
          normal.hessian.row(i).setZero();
          normal.hessian.col(i).setZero();
          normal.hessian(i, i) = 1.0;
        }
      }
      if (normal.gradient.lpNorm<Eigen::Infinity>() < 1e-8) {break;}

      const StateVector scale = normal.hessian.diagonal().cwiseMax(1.0);
      bool improved = false;
      for (int attempt = 0; attempt < 10; ++attempt) {
        Eigen::MatrixXd damped = normal.hessian;
        damped.diagonal() += lambda * scale;
        const Eigen::LDLT<Eigen::MatrixXd> solver(damped);
        if (solver.info() == Eigen::Success && solver.isPositive()) {
          const StateVector step = solver.solve(-normal.gradient);
          if (solver.info() == Eigen::Success && step.allFinite()) {
            StateVector trial = state + step;
            trial.tail(bias_size()) =
              trial.tail(bias_size()).cwiseMax(0.0).cwiseMin(max_link_bias_m);
            const double next = evaluate(trial).robust;
            if (next < cost) {
              state = std::move(trial);
              lambda = std::max(lambda * 0.25, 1e-12);
              improved = next < cost - 1e-12 * std::max(1.0, cost);
              break;
            }
          }
        }
        lambda *= 10.0;
      }
      if (!improved) {break;}
    }

    NormalEquations information(state.size());
    const RangeCost cost = evaluate(state, &information, false);
    if (!information.hessian.allFinite() || !std::isfinite(cost.robust) ||
      !std::isfinite(cost.squared))
    {
      return {};
    }
    const Eigen::Index poses = pose_size();
    Eigen::MatrixXd pose_information = information.hessian.topLeftCorner(poses, poses);
    // Marginalize free link intercepts before checking pose observability.
    for (Eigen::Index i = poses; i < state.size(); ++i) {
      const auto cross = information.hessian.col(i).head(poses);
      pose_information.noalias() -= cross * cross.transpose() / information.hessian(i, i);
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eigensolver(
      pose_information, Eigen::EigenvaluesOnly);
    if (eigensolver.info() != Eigen::Success) {return {};}
    const auto & values = eigensolver.eigenvalues();
    const double ratio = values[0] > 0.0 ? std::sqrt(values[0] / values[values.size() - 1]) : 0.0;
    const double score = link_bias_ ? evaluate(state).robust : cost.robust;
    return Candidate{std::move(state), std::sqrt(2.0 * score / sample_count_),
      std::sqrt(cost.squared / sample_count_), ratio};
  }

  bool validates_height(const Candidate & best, const Candidate & alternative) const
  {
    const auto height_change = [&](std::size_t robot) {
        if (robot == 0) {return 0.0;}
        const Eigen::Index z = state_size * (robot - 1) + 2;
        return best.state[z] - alternative.state[z];
      };
    std::vector<bool> affected;
    affected.reserve(edges_.size());
    for (const auto & edge : edges_) {
      affected.push_back(std::abs(height_change(edge.a) - height_change(edge.b)) >= 0.01);
    }
    int wins = 0;
    for (int block = 0; block < validation_blocks; ++block) {
      std::size_t count = 0;
      for (std::size_t i = 0; i < edges_.size(); ++i) {
        if (affected[i]) {count += edges_[i].holdouts[block].size();}
      }
      if (count < 2) {continue;}
      const double winner = evaluate(best.state, nullptr, true, block, &affected).robust;
      const double other = evaluate(alternative.state, nullptr, true, block, &affected).robust;
      const double gap = std::sqrt(2.0 * other / count) - std::sqrt(2.0 * winner / count);
      if (gap > branch_score_gap_m) {++wins;}
    }
    return wins >= 2;
  }

private:
  struct Edge
  {
    std::size_t a, b;
    std::vector<RangeSample> samples;
    std::array<std::vector<RangeSample>, validation_blocks> holdouts;
  };

  static void add_bias_cross(
    NormalEquations & normal, Eigen::Index index, Eigen::Index bias, const Block & row)
  {
    if (index < 0) {return;}
    normal.hessian.col(bias).segment<state_size>(index) += row;
    normal.hessian.row(bias).segment<state_size>(index) += row.transpose();
  }

  static void add_block(
    NormalEquations & normal, Eigen::Index index, const Block & row, double weight, double residual)
  {
    if (index < 0) {return;}
    const Block weighted = weight * row;
    normal.gradient.segment<state_size>(index) += residual * weighted;
    normal.hessian.block<state_size, state_size>(index, index) += weighted * row.transpose();
  }

  std::vector<int> ids_;
  std::map<int, std::size_t> indices_;
  std::vector<Eigen::Vector3d> centers_;
  std::vector<Edge> edges_;
  std::size_t sample_count_{0};
  bool link_bias_;
};

bool seed_order(const Seed & left, const Seed & right) {return left.cost < right.cost;}

std::vector<Seed> pair_seeds(const RangeProblem & problem)
{
  const auto & samples = problem.pair_samples();
  Eigen::MatrixXd difference(samples.size(), 3);
  Eigen::VectorXd right_side(samples.size()), height_squared(samples.size());
  std::array<std::vector<Seed>, 3> grid;
  for (int i = 0; i < yaw_grid_size; ++i) {
    const double yaw = (i - yaw_grid_size / 2) * 2.0 * pi / yaw_grid_size;
    const Eigen::Matrix3d rotation = yaw_rotation(yaw).toRotationMatrix();
    for (std::size_t s = 0; s < samples.size(); ++s) {
      difference.row(s) = (samples[s].a - rotation * samples[s].b).transpose();
      right_side[s] = 0.5 * (difference.row(s).squaredNorm() - std::pow(samples[s].distance, 2));
    }
    if (!difference.allFinite() || !right_side.allFinite()) {return {};}
    // The track means were removed, so differencing the squared range equations
    // leaves the norm of the unknown translation in the constant term.
    Eigen::ColPivHouseholderQR<Eigen::MatrixXd> full(difference);
    full.setThreshold(1e-8);
    Eigen::Vector3d translation = Eigen::Vector3d::Zero();
    if (full.rank() > 0) {translation = full.solve(right_side);}
    Block state;
    state << translation, yaw;
    auto full_state = problem.pair_state(state);
    grid[0].push_back({full_state, problem.evaluate(full_state).robust});
    Eigen::ColPivHouseholderQR<Eigen::MatrixXd> horizontal(difference.leftCols<2>());
    horizontal.setThreshold(1e-8);
    const bool has_horizontal_motion = horizontal.rank() > 0;
    Eigen::Vector2d xy = Eigen::Vector2d::Zero();
    if (has_horizontal_motion) {xy = horizontal.solve(right_side);}
    for (std::size_t s = 0; s < samples.size(); ++s) {
      height_squared[s] = std::pow(samples[s].distance, 2) -
        (difference.row(s).head<2>().transpose() - xy).squaredNorm() -
        std::pow(difference(s, 2), 2);
    }
    if (!height_squared.allFinite()) {return {};}
    auto middle = height_squared.data() + height_squared.size() / 2;
    std::nth_element(height_squared.data(), middle, height_squared.data() + height_squared.size());
    const double height = std::sqrt(std::max(1.0, *middle));
    for (int sign = -1; sign <= 1; sign += 2) {
      const double z = sign * height;
      if (has_horizontal_motion) {xy = horizontal.solve(right_side - z * difference.col(2));}
      state << xy, z, yaw;
      auto branch = problem.pair_state(state);
      grid[sign < 0 ? 1 : 2].push_back({branch, problem.evaluate(branch).robust});
    }
  }

  std::vector<Seed> result;
  for (const auto & family : grid) {
    std::vector<Seed> minima;
    for (int i = 0; i < yaw_grid_size; ++i) {
      const auto & seed = family[i];
      if (seed.state.allFinite() && std::isfinite(seed.cost) &&
        seed.cost <= family[(i + yaw_grid_size - 1) % yaw_grid_size].cost &&
        seed.cost <= family[(i + 1) % yaw_grid_size].cost)
      {
        minima.push_back(seed);
      }
    }
    std::stable_sort(minima.begin(), minima.end(), seed_order);
    const auto kept = std::min<std::size_t>(minima.size(), 8);
    result.insert(result.end(), minima.begin(), minima.begin() + kept);
  }
  return result;
}

std::vector<Candidate> refine_seeds(const RangeProblem & problem, const std::vector<Seed> & seeds)
{
  std::vector<Candidate> results;
  for (const auto & seed : seeds) {
    if (auto fit = problem.refine(seed.state)) {results.push_back(std::move(*fit));}
  }
  std::stable_sort(
    results.begin(), results.end(), [](const auto & left, const auto & right) {
      return left.score < right.score;
    });
  std::vector<Candidate> distinct_results;
  for (auto & fit : results) {
    if (std::all_of(
        distinct_results.begin(), distinct_results.end(), [&](const auto & other) {
          return distinct(fit.state, other.state, problem.pose_size(), 0.10, 5.0 * pi / 180.0);
        }))
    {
      distinct_results.push_back(std::move(fit));
    }
  }
  return distinct_results;
}

struct Hypothesis
{
  Pose b_to_a;
  double score;
};

struct Link
{
  Pair robots;
  std::vector<Hypothesis> hypotheses;
};

struct TreeStep
{
  const Link * link;
  int parent, child;
};

std::vector<TreeStep> spanning_tree(
  int reference, const std::vector<Link> & links, const Link * excluded = nullptr)
{
  std::vector<TreeStep> tree;
  std::set<int> known{reference};
  for (;; ) {
    const auto next = std::find_if(
      links.begin(), links.end(), [&](const auto & link) {
        return &link != excluded &&
        (known.count(link.robots.first) != known.count(link.robots.second));
      });
    if (next == links.end()) {break;}
    const auto [a, b] = next->robots;
    const Pair oriented = known.count(a) ? Pair{a, b} : Pair{b, a};
    tree.push_back({&*next, oriented.first, oriented.second});
    known.insert(oriented.second);
  }
  return tree;
}

States compose_tree(
  int reference, const std::vector<TreeStep> & tree,
  const Link * substituted = nullptr, std::size_t alternative = 0)
{
  States poses{{reference, Pose{Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity()}}};
  for (const auto & edge : tree) {
    const auto & parent = poses.at(edge.parent);
    const auto & fit = edge.link->hypotheses[edge.link == substituted ? alternative : 0].b_to_a;
    Pose step = fit;
    if (edge.parent != edge.link->robots.first) {
      step.orientation = fit.orientation.conjugate();
      step.position = step.orientation * -fit.position;
    }
    poses.emplace(
      edge.child, Pose{
          parent.position + parent.orientation * step.position,
          parent.orientation * step.orientation});
  }
  return poses;
}

StateVector reflected_height(StateVector state, Eigen::Index pose_size)
{
  for (Eigen::Index offset = 0; offset < pose_size; offset += state_size) {
    state[offset + 2] *= -1;
  }
  return state;
}

std::vector<Seed> graph_seeds(
  int reference, const RangeProblem & problem, const std::vector<Link> & links,
  const std::vector<TreeStep> & tree, const std::set<int> & reachable)
{
  std::vector<Seed> seeds;
  const auto append = [&](StateVector state) {
      if (std::all_of(
          seeds.begin(), seeds.end(), [&](const auto & prior) {
            return distinct(state, prior.state, problem.pose_size(), 0.10, 5.0 * pi / 180.0);
          }))
      {
        const double cost = problem.evaluate(state).robust;
        if (std::isfinite(cost)) {seeds.push_back({std::move(state), cost});}
      }
    };
  const StateVector best_tree = problem.pack(compose_tree(reference, tree));
  append(best_tree);
  append(reflected_height(best_tree, problem.pose_size()));

  std::vector<const Link *> branches;
  for (const auto & step : tree) {
    if (step.link->hypotheses.size() > 1) {branches.push_back(step.link);}
  }
  const auto gap = [](const Link * link) {
      return link->hypotheses[1].score - link->hypotheses[0].score;
    };
  std::stable_sort(
    branches.begin(), branches.end(), [&](const auto * left, const auto * right) {
      return gap(left) < gap(right);
    });
  for (std::size_t i = 0; i < std::min(tree_substitutions, branches.size()); ++i) {
    for (std::size_t j = 1; j < branches[i]->hypotheses.size(); ++j) {
      append(problem.pack(compose_tree(reference, tree, branches[i], j)));
    }
  }

  // Replacing one link can seed a solution that a noisy tree edge obscures.
  const auto replacements = std::min(alternate_trees, tree.size());
  for (std::size_t i = 0; i < replacements; ++i) {
    const auto other = spanning_tree(reference, links, tree[tree.size() - 1 - i].link);
    const States alternative = compose_tree(reference, other);
    if (alternative.size() != reachable.size()) {continue;}
    const StateVector state = problem.pack(alternative);
    append(state);
    append(reflected_height(state, problem.pose_size()));
  }
  std::stable_sort(seeds.begin(), seeds.end(), seed_order);
  if (seeds.size() > graph_starts) {seeds.resize(graph_starts);}
  return seeds;
}

bool ambiguous(const Candidate & first, const Candidate & second, Eigen::Index pose_size)
{
  return std::abs(first.score - second.score) <= branch_score_gap_m &&
         distinct(
    first.state, second.state, pose_size, branch_position_separation_m,
    branch_yaw_separation_rad);
}

std::optional<TimeBlocks> time_blocks(int reference, const std::vector<const PairSamples *> & pairs)
{
  std::set<int> connected{reference};
  std::size_t previous_size;
  do {
    previous_size = connected.size();
    for (const auto * pair : pairs) {
      const auto [a, b] = pair->robots;
      if (connected.count(a) || connected.count(b)) {
        connected.insert(a);
        connected.insert(b);
      }
    }
  } while (connected.size() > previous_size);

  auto first = std::numeric_limits<int64_t>::max();
  auto last = std::numeric_limits<int64_t>::min();
  for (const auto * pair : pairs) {
    if (!connected.count(pair->robots.first)) {continue;}
    for (const auto & sample : pair->samples) {
      first = std::min(first, sample.time);
      last = std::max(last, sample.time);
    }
  }
  if (first >= last) {return {};}
  return TimeBlocks{first, last};
}

bool has_time_support(const PairSamples & pair, const TimeBlocks & blocks, std::size_t minimum)
{
  std::array<std::size_t, validation_blocks> heldout{};
  std::size_t training = 0;
  for (const auto & sample : pair.samples) {
    const auto block = blocks.validation_index(sample.time);
    if (block == training_block) {
      ++training;
    } else {
      ++heldout[block];
    }
  }
  const auto usable = std::count_if(heldout.begin(), heldout.end(), [](auto n) {return n >= 2;});
  return training >= 2 * minimum / 3 && usable >= 2;
}

class SpatialEstimator : public Estimator
{
public:
  SpatialEstimator(const Config & config, bool use_link_bias)
  : minimum_samples_(config.minimum_samples), minimum_ratio_(config.min_observability),
    use_link_bias_(use_link_bias) {}

  void reset(const std::string &, int reference) override {reference_ = reference;}

  Estimate estimate(int64_t, const std::vector<PairSamples> & pairs) override
  {
    Estimate result;
    result.status = "no_observable_connection";
    std::vector<Link> links;
    std::vector<const PairSamples *> supported;
    std::vector<const PairSamples *> eligible;
    std::vector<std::size_t> eligible_rows;
    for (const auto & pair : pairs) {
      auto & row = result.pairs.emplace_back(
        PairResult{pair.robots, pair.available, pair.samples.size(), {}, "insufficient_samples"});
      if (pair.samples.size() < static_cast<std::size_t>(minimum_samples_)) {continue;}
      if (pair.robots.first == pair.robots.second ||
        !std::all_of(pair.samples.begin(), pair.samples.end(), finite))
      {
        row.status = "nonfinite_fit";
        continue;
      }
      eligible.push_back(&pair);
      eligible_rows.push_back(result.pairs.size() - 1);
    }
    const auto validation = use_link_bias_ ? time_blocks(reference_, eligible) : std::nullopt;
    const auto * blocks = validation ? &*validation : nullptr;
    for (std::size_t i = 0; i < eligible.size(); ++i) {
      const auto & pair = *eligible[i];
      auto & row = result.pairs[eligible_rows[i]];
      if (use_link_bias_ && (!blocks || !has_time_support(pair, *blocks, minimum_samples_))) {
        row.status = "insufficient_validation_samples";
        if (pair.robots.first == reference_ || pair.robots.second == reference_) {
          result.status = "height_unconfirmed";
        }
        continue;
      }
      supported.push_back(&pair);
      auto link = fit_link(pair, row, blocks);
      if (!link.hypotheses.empty()) {links.push_back(std::move(link));}
    }
    std::stable_sort(
      links.begin(), links.end(), [](const auto & left, const auto & right) {
        return std::tie(left.hypotheses.front().score, left.robots) <
        std::tie(right.hypotheses.front().score, right.robots);
      });

    const auto tree = spanning_tree(reference_, links);
    if (tree.empty()) {return result;}
    std::set<int> reachable{reference_};
    for (const auto & step : tree) {reachable.insert(step.child);}
    supported.erase(
      std::remove_if(
        supported.begin(), supported.end(), [&](const auto * pair) {
          return !reachable.count(pair->robots.first) || !reachable.count(pair->robots.second);
        }), supported.end());
    const RangeProblem problem(reference_, supported, use_link_bias_, blocks);
    const auto seeds = graph_seeds(reference_, problem, links, tree, reachable);
    auto solutions = refine_seeds(problem, seeds);
    if (solutions.empty()) {return result;}
    if (!use_link_bias_ && solutions.front().observability < minimum_ratio_) {return result;}

    // Check the reflected solution even if the budget for ranked starts dropped it.
    if (auto mirror = problem.refine(
        reflected_height(solutions.front().state, problem.pose_size())))
    {
      solutions.push_back(std::move(*mirror));
    }
    const auto best = std::min_element(
      solutions.begin(), solutions.end(), [](const auto & a, const auto & b) {
        return a.score < b.score;
      });
    if (best->observability < minimum_ratio_) {
      if (use_link_bias_) {result.status = "height_unconfirmed";}
      return result;
    }
    if (use_link_bias_) {
      return validated_result(std::move(result), supported, problem, solutions, *best);
    }
    if (std::any_of(
        solutions.begin(), solutions.end(), [&](const auto & candidate) {
          return ambiguous(*best, candidate, problem.pose_size());
        }))
    {
      result.status = "ambiguous";
      return result;
    }
    result.transforms = problem.unpack(best->state);
    result.status = "accepted";
    return result;
  }

private:
  Estimate validated_result(
    Estimate result, const std::vector<const PairSamples *> & supported,
    const RangeProblem & problem, const std::vector<Candidate> & candidates,
    const Candidate & best) const
  {
    for (const auto & candidate : candidates) {
      if (distinct_height(best.state, candidate.state, problem.pose_size())) {
        if (!problem.validates_height(best, candidate)) {
          result.status = "height_unconfirmed";
          return result;
        }
      } else if (ambiguous(best, candidate, problem.pose_size())) {
        result.status = "ambiguous";
        return result;
      }
    }

    // Refit using all samples after validation. If the refit jumps out of the
    // validated branch, keep accumulating data before publishing a new pose.
    const RangeProblem all(reference_, supported, true);
    auto state = all.pack(problem.unpack(best.state));
    state.tail(all.bias_size()) = best.state.tail(problem.bias_size());
    const auto final_fit = all.refine(std::move(state));
    result.status = "height_unconfirmed";
    if (!final_fit || final_fit->observability < minimum_ratio_) {return result;}
    auto poses = all.unpack(final_fit->state);
    const auto refit = problem.pack(poses);
    if (distinct_height(best.state, refit, problem.pose_size()) ||
      distinct(
        best.state, refit, problem.pose_size(), branch_position_separation_m,
        branch_yaw_separation_rad))
    {
      return result;
    }
    result.transforms = std::move(poses);
    result.link_bias_refinement_applied = true;
    result.status = "accepted";
    return result;
  }

  Link fit_link(const PairSamples & pair, PairResult & row, const TimeBlocks * blocks) const
  {
    Link link{pair.robots, {}};
    const RangeProblem problem(pair.robots.first, {&pair}, use_link_bias_, blocks);
    const auto candidates = refine_seeds(problem, pair_seeds(problem));
    row.status = "nonfinite_fit";
    if (candidates.empty()) {return link;}
    const auto & best = candidates.front();
    const bool has_alternative = std::any_of(
      candidates.begin(), candidates.end(), [&](const auto & other) {
        return ambiguous(best, other, problem.pose_size());
      });
    row.fit = PairFit{problem.unpack(best.state).at(pair.robots.second), best.rmse,
      best.observability, has_alternative};
    row.status = best.observability < minimum_ratio_ ? "unobservable" :
      (has_alternative ? "ambiguous" : "valid");
    for (const auto & fit : candidates) {
      if (fit.observability >= minimum_ratio_) {
        link.hypotheses.push_back({problem.unpack(fit.state).at(pair.robots.second), fit.score});
        if (link.hypotheses.size() >= pair_alternatives) {break;}
      }
    }
    return link;
  }

  int minimum_samples_;
  double minimum_ratio_;
  bool use_link_bias_;
  int reference_{-1};
};
}  // namespace

std::unique_ptr<Estimator> make_spatial_estimator(const Config & config, bool use_link_bias)
{
  return std::make_unique<SpatialEstimator>(config, use_link_bias);
}
}  // namespace online_localization
