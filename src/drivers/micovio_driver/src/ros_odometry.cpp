#include "micovio_driver/decoder.hpp"

#include <Eigen/Geometry>
#include <cmath>
#include <limits>

namespace micovio_driver
{
namespace
{
using Eigen::Matrix3d;
using Eigen::Vector3d;
const Matrix3d frd_to_flu = Vector3d(1, -1, -1).asDiagonal();
const Matrix3d ned_to_enu = (Matrix3d() << 0, 1, 0, 1, 0, 0, 0, 0, -1).finished();

void covariance(const float * upper, const Matrix3d & linear, const Matrix3d & angular,
  std::array<double, 36> & result)
{
  if (!std::isfinite(upper[0])) {return;}
  using Matrix6 = Eigen::Matrix<double, 6, 6, Eigen::RowMajor>;
  Matrix6 source;
  for (int i = 0, k = 0; i < 6; ++i) {
    for (int j = i; j < 6; ++j) {
      source(i, j) = source(j, i) = upper[k++];
    }
  }
  if (!source.allFinite()) {return;}
  Matrix6 transform = Matrix6::Zero();
  transform.topLeftCorner<3, 3>() = linear;
  transform.bottomRightCorner<3, 3>() = angular;
  Eigen::Map<Matrix6> mapped(result.data());
  mapped = transform * source * transform.transpose();
}
}  // namespace

// Use the original MAVLink frame IDs before PX4 folds ENU/FLU into NED/FRD.
std::optional<nav_msgs::msg::Odometry> ros_odometry(const mavlink_odometry_t & in)
{
  Matrix3d world;
  switch (in.frame_id) {
    case MAV_FRAME_LOCAL_NED: world = ned_to_enu; break;
    case MAV_FRAME_LOCAL_FRD: world = frd_to_flu; break;
    case MAV_FRAME_LOCAL_ENU:
    case MAV_FRAME_LOCAL_FLU: world.setIdentity(); break;
    default: return std::nullopt;
  }
  const Vector3d position(in.x, in.y, in.z);
  Eigen::Quaterniond q(in.q[0], in.q[1], in.q[2], in.q[3]);
  if (!position.allFinite() || !q.coeffs().allFinite() || q.norm() < 1e-6 || in.quality < 0) {
    return std::nullopt;
  }
  // The module reports the attitude of its FRD body in the local reference frame.
  const Matrix3d rotation = world * q.normalized().toRotationMatrix() * frd_to_flu;
  const Eigen::Quaterniond attitude(rotation);
  nav_msgs::msg::Odometry out;
  out.header.frame_id = "odom";
  out.child_frame_id = "base_link";
  const Vector3d p = world * position;
  auto & pose = out.pose.pose;
  pose.position.x = p.x();
  pose.position.y = p.y();
  pose.position.z = p.z();
  pose.orientation.x = attitude.x();
  pose.orientation.y = attitude.y();
  pose.orientation.z = attitude.z();
  pose.orientation.w = attitude.w();

  // nav_msgs requires twist in child_frame_id, including for local-frame velocities.
  Matrix3d velocity = Matrix3d::Constant(std::numeric_limits<double>::quiet_NaN());
  const bool geographic = in.frame_id == MAV_FRAME_LOCAL_NED || in.frame_id == MAV_FRAME_LOCAL_ENU;
  switch (in.child_frame_id) {
    case MAV_FRAME_BODY_FRD:
    case MAV_FRAME_BODY_NED:
    case MAV_FRAME_BODY_OFFSET_NED: velocity = frd_to_flu; break;
    case MAV_FRAME_LOCAL_NED:
      if (geographic) {velocity = rotation.transpose() * ned_to_enu;}
      break;
    case MAV_FRAME_LOCAL_ENU:
      if (geographic) {velocity = rotation.transpose();}
      break;
    case MAV_FRAME_LOCAL_FRD:
      if (!geographic) {velocity = rotation.transpose() * frd_to_flu;}
      break;
    case MAV_FRAME_LOCAL_FLU:
      if (!geographic) {velocity = rotation.transpose();}
      break;
  }
  const Vector3d v = velocity * Vector3d(in.vx, in.vy, in.vz);
  auto & twist = out.twist.twist;
  twist.linear.x = v.x();
  twist.linear.y = v.y();
  twist.linear.z = v.z();
  twist.angular.x = in.rollspeed;
  twist.angular.y = -in.pitchspeed;
  twist.angular.z = -in.yawspeed;
  if (in.estimator_type != MAV_ESTIMATOR_TYPE_NAIVE) {
    covariance(in.pose_covariance, world, world, out.pose.covariance);
    if (velocity.allFinite()) {
      covariance(in.velocity_covariance, velocity, frd_to_flu, out.twist.covariance);
    }
  }
  return out;
}
}  // namespace micovio_driver
