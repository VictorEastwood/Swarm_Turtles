#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/string.hpp>
#include <vector>
#include <chrono>
#include <cstdint>
#include <sstream>
#include <iomanip>
#include <mutex>
#include <cstring>
#include <exception>
#include <optional>
#include <stdexcept>
#include <utility>
#include "nlink_interfaces/msg/linktrack_nodeframe0.hpp"
#include "nlink_interfaces/msg/linktrack_nodeframe2.hpp"
#include "nlink_interfaces/msg/linktrack_node_dt_info.hpp"
#include "nlink_interfaces/msg/robot_distance.hpp"
#include "robot_interfaces/msg/robot_distance.hpp"
#include "robot_interfaces/msg/robot_odom_dist.hpp"

#pragma pack(push, 1)
typedef struct
{
    uint32_t system_time;
    float position[3];
    float angle[3];
} NlinkDtInfo;
#pragma pack(pop)

class NlinkDtNode : public rclcpp::Node
{
public:
    NlinkDtNode();

private:
    using Frame2 = nlink_interfaces::msg::LinktrackNodeframe2;
    using SteadyClock = std::chrono::steady_clock;
    using FrameKey = std::pair<uint8_t, uint32_t>;

    struct Frame2Snapshot
    {
        Frame2::ConstSharedPtr message;
        SteadyClock::time_point received_at;
        std::chrono::nanoseconds age_at_receive;
    };

    rclcpp::TimerBase::SharedPtr nlink_dt_pub_timer_;
    rclcpp::Publisher<nlink_interfaces::msg::LinktrackNodeDtInfo>::SharedPtr dt_pub_;
    rclcpp::Publisher<robot_interfaces::msg::RobotOdomDist>::SharedPtr robot_odom_dist_pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<Frame2>::SharedPtr nlink_frame2_sub_;
    rclcpp::Subscription<nlink_interfaces::msg::LinktrackNodeframe0>::SharedPtr nlink_frame0_sub_;
    nlink_interfaces::msg::LinktrackNodeframe0 nlink_frame0_info_;
    nlink_interfaces::msg::LinktrackNodeframe0 nlink_frame0_info_last_;
    // The local subscriptions and send timer run on the same single-threaded executor.
    std::optional<Frame2Snapshot> latest_frame2_;
    std::optional<FrameKey> last_sent_frame_;
    std::chrono::nanoseconds frame2_max_age_;
    rclcpp::Clock system_clock_{RCL_SYSTEM_TIME};
    const char * frame2_rejection_{nullptr};
    bool local_send_paused_{false};
    nav_msgs::msg::Odometry odom_info_;
    bool has_odometry_{false};
    std::mutex nlink_frame0_callback_mutex_;
    rclcpp::Serialization<nlink_interfaces::msg::LinktrackNodeDtInfo> serialization;

    void nlink_dt_pub_timer_callback();
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void nlink_frame0_callback(const nlink_interfaces::msg::LinktrackNodeframe0::SharedPtr msg);
    void nlink_frame2_callback(Frame2::ConstSharedPtr msg, const rclcpp::MessageInfo & info);
    void report_local_send_paused(const char * reason);
};

NlinkDtNode::NlinkDtNode() : Node("nlink_dt_node")
{
    RCLCPP_INFO(this->get_logger(), "Nlink DT Node started");

    this->declare_parameter<std::string>("odom_topic", "/Odometry");
    this->declare_parameter<std::string>("dt_topic", "nlink_linktrack_data_transmission");
    rcl_interfaces::msg::ParameterDescriptor frame_age_descriptor;
    frame_age_descriptor.description = "Maximum local NodeFrame2 age at transmission in milliseconds";
    frame_age_descriptor.read_only = true;
    const auto frame2_max_age_ms = this->declare_parameter<int64_t>(
        "frame2_max_age_ms", 150, frame_age_descriptor);
    if (frame2_max_age_ms <= 0 ||
        frame2_max_age_ms > std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::nanoseconds::max()).count()) {
        throw std::invalid_argument("frame2_max_age_ms must be a positive duration in milliseconds");
    }
    frame2_max_age_ = std::chrono::milliseconds(frame2_max_age_ms);

    std::string odom_topic, dt_topic;
    this->get_parameter("odom_topic", odom_topic);
    this->get_parameter("dt_topic", dt_topic);

    dt_pub_ = this->create_publisher<nlink_interfaces::msg::LinktrackNodeDtInfo>(dt_topic, rclcpp::QoS(10));
    robot_odom_dist_pub_ = this->create_publisher<robot_interfaces::msg::RobotOdomDist>("robot_odom_dist", rclcpp::QoS(10));
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        odom_topic,
        rclcpp::QoS(10),
        std::bind(&NlinkDtNode::odom_callback, this, std::placeholders::_1));

    nlink_frame0_sub_ = this->create_subscription<nlink_interfaces::msg::LinktrackNodeframe0>(
        "nlink_linktrack_nodeframe0",
        rclcpp::QoS(10),
        std::bind(&NlinkDtNode::nlink_frame0_callback, this, std::placeholders::_1));

    nlink_frame2_sub_ = this->create_subscription<Frame2>(
        "nlink_linktrack_nodeframe2",
        rclcpp::SensorDataQoS().keep_last(1),
        [this](Frame2::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
            nlink_frame2_callback(std::move(msg), info);
        });

    RCLCPP_INFO(this->get_logger(), "Test subscriber created for topic: %s", dt_topic.c_str());

    nlink_dt_pub_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(200),
        std::bind(&NlinkDtNode::nlink_dt_pub_timer_callback, this));
}

void NlinkDtNode::nlink_dt_pub_timer_callback()
{
    const auto local_time = system_clock_.now();
    if (!has_odometry_) {
        return;
    }
    if (!latest_frame2_ ||
        SteadyClock::now() - latest_frame2_->received_at >
        frame2_max_age_ - latest_frame2_->age_at_receive) {
        if (frame2_rejection_) {
            report_local_send_paused(frame2_rejection_);
        } else if (latest_frame2_) {
            report_local_send_paused("cached NodeFrame2 is expired");
        }
        return;
    }

    const auto & frame = *latest_frame2_->message;
    const FrameKey key{frame.id, frame.system_time};
    if (last_sent_frame_ && *last_sent_frame_ == key) {
        report_local_send_paused("NodeFrame2 system_time has not advanced");
        return;
    }

    nlink_interfaces::msg::LinktrackNodeDtInfo dt_msg;
    robot_interfaces::msg::RobotOdomDist robot_odom_dist_msg_self;
    dt_msg.id = frame.id;
    dt_msg.system_time = frame.system_time;
    dt_msg.pose = odom_info_.pose.pose;
    robot_odom_dist_msg_self.id = frame.id;
    robot_odom_dist_msg_self.local_time = local_time;
    robot_odom_dist_msg_self.system_time = frame.system_time;
    robot_odom_dist_msg_self.odom = odom_info_;
    dt_msg.distances.reserve(frame.nodes.size());
    robot_odom_dist_msg_self.distances.reserve(frame.nodes.size());
    for (const auto & node : frame.nodes) {
        nlink_interfaces::msg::RobotDistance distance_msg;
        distance_msg.id = node.id;
        distance_msg.dis = node.dis;
        distance_msg.fp_rssi = node.fp_rssi;
        distance_msg.rx_rssi = node.rx_rssi;
        dt_msg.distances.push_back(distance_msg);

        robot_interfaces::msg::RobotDistance robot_distance_msg_self;
        robot_distance_msg_self.id = node.id;
        robot_distance_msg_self.dis = node.dis;
        robot_distance_msg_self.fp_rssi = node.fp_rssi;
        robot_distance_msg_self.rx_rssi = node.rx_rssi;
        robot_odom_dist_msg_self.distances.push_back(robot_distance_msg_self);
    }
    dt_pub_->publish(dt_msg);
    robot_odom_dist_pub_->publish(robot_odom_dist_msg_self);
    last_sent_frame_ = key;
    if (local_send_paused_) {
        local_send_paused_ = false;
        RCLCPP_INFO(get_logger(), "Local Data_Trans resumed with a fresh NodeFrame2");
    }
}

void NlinkDtNode::nlink_frame0_callback(const nlink_interfaces::msg::LinktrackNodeframe0::SharedPtr msg)
{
    const auto local_time = rclcpp::Clock(RCL_SYSTEM_TIME).now();
    if (!rclcpp::ok() || !msg)
        return;

    std::lock_guard<std::mutex> nlink_frame0_callback_mutex_lock(nlink_frame0_callback_mutex_);
    {
        nlink_frame0_info_last_ = nlink_frame0_info_;
        nlink_frame0_info_ = *msg;
        // RCLCPP_INFO(this->get_logger(), "Frame id: %d, Role: %d, Nodes count: %zu",
        //             nlink_frame0_info_.id,
        //             nlink_frame0_info_.role,
        //             nlink_frame0_info_.nodes.size());

        for (size_t i = 0; i < nlink_frame0_info_.nodes.size(); ++i)
        {
            const auto &node = nlink_frame0_info_.nodes[i];
            if (node.data.empty())
            {
                RCLCPP_WARN(this->get_logger(), "Ignoring empty UWB payload from node %u",
                            static_cast<unsigned>(node.id));
                continue;
            }
            nlink_interfaces::msg::LinktrackNodeDtInfo deserialized_msg;
            try
            {
                rclcpp::SerializedMessage deserialized_serialized_msg(node.data.size());
                auto &serialized = deserialized_serialized_msg.get_rcl_serialized_message();
                std::memcpy(serialized.buffer, node.data.data(), node.data.size());
                serialized.buffer_length = node.data.size();
                serialization.deserialize_message(&deserialized_serialized_msg, &deserialized_msg);
            }
            catch (const std::exception &error)
            {
                RCLCPP_WARN(this->get_logger(),
                            "Ignoring invalid UWB payload from node %u (%zu bytes): %s",
                            static_cast<unsigned>(node.id), node.data.size(), error.what());
                continue;
            }

            robot_interfaces::msg::RobotOdomDist robot_odom_dist_msg_sub;
            robot_odom_dist_msg_sub.id = deserialized_msg.id;
            robot_odom_dist_msg_sub.local_time = local_time;
            robot_odom_dist_msg_sub.system_time = deserialized_msg.system_time;
            robot_odom_dist_msg_sub.odom.pose.pose.position = deserialized_msg.pose.position;
            robot_odom_dist_msg_sub.odom.pose.pose.orientation = deserialized_msg.pose.orientation;
            for (const auto &distance : deserialized_msg.distances)
            {
                robot_interfaces::msg::RobotDistance robot_distance_msg_sub;
                robot_distance_msg_sub.id = distance.id;
                robot_distance_msg_sub.dis = distance.dis;
                robot_distance_msg_sub.fp_rssi = distance.fp_rssi;
                robot_distance_msg_sub.rx_rssi = distance.rx_rssi;
                robot_odom_dist_msg_sub.distances.push_back(robot_distance_msg_sub);
            }
            robot_odom_dist_pub_->publish(robot_odom_dist_msg_sub);
        }
    }
}

void NlinkDtNode::nlink_frame2_callback(Frame2::ConstSharedPtr msg, const rclcpp::MessageInfo & info)
{
    if (!rclcpp::ok() || !msg) {
        return;
    }
    // The parser and Data_Trans share the host clock. A callback arrival time alone
    // would make a delayed DDS sample look fresh.
    const auto received_at = SteadyClock::now();
    const auto received_unix_ns = system_clock_.now().nanoseconds();
    const auto & rmw_info = info.get_rmw_message_info();
    // Humble's intra-process delivery does not populate the DDS source timestamp.
    const auto published_unix_ns = rmw_info.from_intra_process ? 0 : rmw_info.source_timestamp;
    if (published_unix_ns <= 0 || published_unix_ns > received_unix_ns) {
        frame2_rejection_ = "NodeFrame2 has no usable same-host RMW source timestamp";
        return;
    }
    const auto age_at_receive = std::chrono::nanoseconds(received_unix_ns - published_unix_ns);
    if (age_at_receive > frame2_max_age_) {
        frame2_rejection_ = "NodeFrame2 arrived after its age limit";
        return;
    }
    latest_frame2_ = Frame2Snapshot{std::move(msg), received_at, age_at_receive};
    frame2_rejection_ = nullptr;
}

void NlinkDtNode::report_local_send_paused(const char * reason)
{
    if (!local_send_paused_) {
        local_send_paused_ = true;
        RCLCPP_WARN(get_logger(), "Local Data_Trans paused: %s", reason);
    }
}

void NlinkDtNode::odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    if (!rclcpp::ok() || !msg)
        return;

    odom_info_ = *msg;
    has_odometry_ = true;
    // double x = odom_info_.pose.pose.position.x;
    // double y = odom_info_.pose.pose.position.y;
    // double z = odom_info_.pose.pose.position.z;
    // RCLCPP_INFO(this->get_logger(), "odom_callback received: x=%.3f, y=%.3f, z=%.3f", x, y, z);
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<NlinkDtNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
