#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>

#include <nav_msgs/msg/odometry.hpp>
#include <nlink_interfaces/msg/linktrack_nodeframe2.hpp>
#include <px4_msgs/msg/sensor_gps.hpp>
#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/turtle_observation.hpp>

namespace
{
using Frame = nlink_interfaces::msg::LinktrackNodeframe2;
using Odom = nav_msgs::msg::Odometry;
using Gps = px4_msgs::msg::SensorGps;
using Packet = robot_interfaces::msg::TurtleObservation;
using Clock = std::chrono::steady_clock;

class TurtlePublisher : public rclcpp::Node
{
public:
  TurtlePublisher() : Node("turtle_observation")
  {
    domain_ = get_node_base_interface()->get_context()->get_domain_id();
    odom_limit_ = declare_parameter<int>("odom_max_age_ms", 100);
    rtk_limit_ = declare_parameter<int>("rtk_max_age_ms", 300);
    if (odom_limit_ <= 0 || rtk_limit_ <= 0) {
      throw std::invalid_argument("Sensor age limits must be positive");
    }
    publisher_ = create_publisher<Packet>("/turtle/observation", rclcpp::QoS(20));
    odometry_ = create_subscription<Odom>(
      "/Odometry", rclcpp::QoS(1), [this](Odom::ConstSharedPtr msg) {odom_ = std::move(msg);});
    gps_ = create_subscription<Gps>(
      "/fmu/out/vehicle_gps_position", rclcpp::SensorDataQoS().keep_last(1),
      [this](Gps::ConstSharedPtr msg) {rtk_ = std::move(msg);});
    frames_ = create_subscription<Frame>(
      "nlink_linktrack_nodeframe2", rclcpp::QoS(5),
      [this](const Frame & frame) {publish(frame);});
    RCLCPP_INFO(get_logger(), "Domain %u: NodeFrame2 -> %s", domain_, publisher_->get_topic_name());
  }

private:
  void publish(const Frame & frame)
  {
    const auto key = std::make_pair(frame.id, frame.system_time);
    if (last_ == key) {return;}
    last_ = key;

    Packet packet;
    packet.domain_id = domain_;
    packet.id = frame.id;
    packet.system_time = frame.system_time;
    packet.distances.reserve(frame.nodes.size());
    for (const auto & peer : frame.nodes) {
      auto & distance = packet.distances.emplace_back();
      distance.id = peer.id;
      distance.dis = peer.dis;
      distance.fp_rssi = peer.fp_rssi;
      distance.rx_rssi = peer.rx_rssi;
    }

    // The two drivers use different host clocks. Check age in the original clock
    // before assigning the common UWB timestamp to the snapshot.
    packet.odom_age_ms = -1;
    if (odom_) {
      const auto age = (now() - rclcpp::Time(odom_->header.stamp)).nanoseconds();
      if (age >= 0 && age <= odom_limit_ * 1000000LL) {
        packet.has_odom = true;
        packet.odom_age_ms = age / 1000000;
        packet.odom = *odom_;
      }
    }
    packet.odom.header.stamp.sec = frame.system_time / 1000;
    packet.odom.header.stamp.nanosec = (frame.system_time % 1000) * 1000000U;

    packet.rtk_age_ms = -1;
    packet.latitude_deg = packet.longitude_deg = NAN;
    packet.altitude_msl_m = packet.altitude_ellipsoid_m = NAN;
    packet.heading = packet.eph = packet.epv = NAN;
    const auto us = std::chrono::duration_cast<std::chrono::microseconds>(
      Clock::now().time_since_epoch()).count();
    if (rtk_ && rtk_->timestamp_sample > 0 && rtk_->timestamp_sample <= uint64_t(us) &&
      uint64_t(us) - rtk_->timestamp_sample <= uint64_t(rtk_limit_) * 1000)
    {
      packet.has_rtk = true;
      packet.rtk_age_ms = (uint64_t(us) - rtk_->timestamp_sample) / 1000;
      packet.fix_type = rtk_->fix_type;
      packet.satellites_used = rtk_->satellites_used;
      packet.time_utc_usec = rtk_->time_utc_usec;
      packet.latitude_deg = rtk_->latitude_deg;
      packet.longitude_deg = rtk_->longitude_deg;
      packet.altitude_msl_m = rtk_->altitude_msl_m;
      packet.altitude_ellipsoid_m = rtk_->altitude_ellipsoid_m;
      packet.heading = rtk_->heading;
      packet.eph = rtk_->eph;
      packet.epv = rtk_->epv;
      packet.rtk_fixed = packet.fix_type == Gps::FIX_TYPE_RTK_FIXED &&
        std::abs(packet.latitude_deg) <= 90 && std::abs(packet.longitude_deg) <= 180;
    }
    if (!packet.has_odom || !packet.has_rtk) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "UWB %u: fresh MicoVIO=%d RTK frame=%d", packet.id, packet.has_odom, packet.has_rtk);
    }
    publisher_->publish(packet);
  }

  unsigned domain_;
  int odom_limit_, rtk_limit_;
  std::optional<std::pair<uint8_t, uint32_t>> last_;
  Odom::ConstSharedPtr odom_;
  Gps::ConstSharedPtr rtk_;
  rclcpp::Publisher<Packet>::SharedPtr publisher_;
  rclcpp::Subscription<Odom>::SharedPtr odometry_;
  rclcpp::Subscription<Gps>::SharedPtr gps_;
  rclcpp::Subscription<Frame>::SharedPtr frames_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TurtlePublisher>());
  rclcpp::shutdown();
}
