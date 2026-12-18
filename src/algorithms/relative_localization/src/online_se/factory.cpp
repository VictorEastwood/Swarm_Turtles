#include "online_se.hpp"

#include <stdexcept>

namespace online_localization
{
std::unique_ptr<Estimator> make_planar_estimator(
  const std::string & algorithm,
  const Config & config);
std::unique_ptr<Estimator> make_spatial_estimator(const Config & config, bool use_link_bias);

namespace
{
bool is_spatial_algorithm(const std::string & name)
{
  return name == "v1_huber_graph_3d" || name == "v2_huber_graph_3d";
}

std::string canonical_algorithm(const std::string & name)
{
  if (name == "basic_ls_v1" || name == "v1_basic_ls_2d") {return "basic_ls_v1";}
  if (name == "two_stage_gnc_v1" || name == "v1_two_stage_gnc_2d") {return "two_stage_gnc_v1";}
  if (name == "huber_tree_v2" || name == "v2_huber_tree_2d") {return "huber_tree_v2";}
  if (name == "huber_bias_v3" || name == "v3_huber_bias_2d") {return "huber_bias_v3";}
  if (is_spatial_algorithm(name)) {return name;}
  throw std::invalid_argument(
          "unknown algorithm '" + name +
          "'; choose basic_ls_v1, two_stage_gnc_v1, huber_tree_v2, huber_bias_v3, "
          "v1_huber_graph_3d or v2_huber_graph_3d");
}
}  // namespace

PoseMode pose_mode(const std::string & algorithm)
{
  return is_spatial_algorithm(canonical_algorithm(algorithm)) ?
         PoseMode::spatial : PoseMode::planar;
}

std::unique_ptr<Estimator> make_estimator(const std::string & algorithm, const Config & config)
{
  const auto canonical = canonical_algorithm(algorithm);
  if (is_spatial_algorithm(canonical)) {
    return make_spatial_estimator(config, canonical == "v2_huber_graph_3d");
  }
  return make_planar_estimator(canonical, config);
}
}  // namespace online_localization
