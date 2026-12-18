#include "online_se/online_se.hpp"

#include <Eigen/Geometry>

#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace loc = online_localization;

void require(bool result, const char * text)
{
  if (!result) {throw std::runtime_error(text);}
}

auto snapshot(int total, bool include_closure = true)
{
  const std::array<loc::Pose, 3> frames{{
    {}, {{9.5, -2.8, 0.0}, loc::yaw_rotation(0.4)},
    {{6.5, 11.0, 0.0}, loc::yaw_rotation(-0.6)}}};
  const std::array<int, 3> ids{1, 3, 9};
  std::vector<loc::PairSamples> edges;
  const auto world = [&](int i, double t) -> Eigen::Vector3d {
      const double k = 0.6 + 0.18 * i;
      return frames[i].position +
             Eigen::Vector3d(
        1.2 * t + 7.0 * std::cos(k * t + i),
        5.0 * std::sin(k * 1.4 * t - i) + 0.5 * t, 0.0);
    };
  for (int a = 0; a < 2; ++a) {
    for (int b = a + 1; b < 3; ++b) {
      if (!include_closure && a != 0) {continue;}
      loc::PairSamples edge{{ids[a], ids[b]}, static_cast<std::size_t>(total), {}};
      const double bias = a == 1 ? -0.15 : b == 1 ? 0.2 : 0.1;
      for (int i = 0; i < total; ++i) {
        const auto x = world(a, i * 0.09);
        const auto y = world(b, i * 0.09);
        const Eigen::Vector3d u = frames[a].orientation.conjugate() * (x - frames[a].position);
        const Eigen::Vector3d v = frames[b].orientation.conjugate() * (y - frames[b].position);
        edge.samples.push_back({u, v, (x - y).norm() + bias});
      }
      edges.push_back(std::move(edge));
    }
  }
  return edges;
}

int main()
{
  auto v3 = loc::make_estimator("huber_bias_v3", {});
  auto v2 = loc::make_estimator("huber_tree_v2", {});
  v3->reset("one", 1);
  v2->reset("one", 1);
  const auto check = [&](int ts, int size, bool should_refine, bool closure = true) {
      const auto edges = snapshot(size, closure);
      const auto baseline = v2->estimate(ts, edges);
      const auto actual = v3->estimate(ts, edges);
      require(baseline.transforms.size() == 2, "synthetic graph should be solvable");
      require(actual.transforms.size() == baseline.transforms.size(), "coverage changed");
      require(actual.link_bias_refinement_applied == should_refine, "incorrect V3 gate decision");
      if (!should_refine) {
        for (const auto & [id, seed] : baseline.transforms) {
          require(actual.transforms.at(id).position == seed.position, "fallback position differs");
          require(
            actual.transforms.at(id).orientation.coeffs() == seed.orientation.coeffs(),
            "fallback yaw differs");
        }
      }
    };
  check(0, 145, false);
  check(29000, 146, false);
  check(30000, 147, true);
  check(60000, 147, false);
  check(61000, 148, false);
  check(91000, 149, true);
  check(93000, 150, false, false);
  check(124000, 151, false);
  check(154000, 152, true);
  v3->reset("two", 1);
  check(184000, 153, false);
  std::cout <<
    "V3 gate: initial solve, 30 s boundary, stale samples, missing cycle and run reset passed\n";
}
