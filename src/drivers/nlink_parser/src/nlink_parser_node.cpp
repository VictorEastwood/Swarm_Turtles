/**
 * @file nlink_parser_node.cpp
 * @brief Nlink Parser Node for ROS2 - A comprehensive parser for NoopLoop LinkTrack UWB devices
 *
 * @copyright Based on original work from NoopLoop (nooploop.cn)
 *
 * This node provides ROS2 interface for NoopLoop LinkTrack UWB positioning systems.
 * It handles multiple protocol frames including tag and node data, supporting various
 * LinkTrack device models and firmware versions.
 *
 * Key features:
 * - Real-time serial data parsing for UWB devices
 * - Support for multiple protocol frames (TagFrame0, NodeFrame0-6)
 * - Data transmission capability to devices
 * - Configurable serial port parameters
 * - Efficient protocol extraction and message publishing
 *
 * Supported protocols:
 * - LinkTrack TagFrame0: Tag position, IMU, and distance data
 * - LinkTrack NodeFrame0-6: Various node configurations and data formats
 * - Data transmission: Bidirectional communication with devices
 *
 * @author Wu Shidong (吴世栋)
 *
 * @based_on Original nlink_parser by NoopLoop (nooploop.cn)
 * @repo_based_on https://github.com/nooploop-dev/nlink_parser
 *
 */

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <serial/serial.h>
#include <memory>
#include <chrono>
#include <unordered_map>
#include <iomanip>
#include <iostream>
#include <vector>
#include <algorithm>
#include <std_msgs/msg/string.hpp>

#include "init_serial.h"
#include "protocol_extracter/nprotocol_extracter.h"
#include "nlink_unpack/nlink_utils.h"
#include "nlink_interfaces/msg/linktrack_anchorframe0.hpp"
#include "nlink_interfaces/msg/linktrack_nodeframe0.hpp"
#include "nlink_interfaces/msg/linktrack_nodeframe1.hpp"
#include "nlink_interfaces/msg/linktrack_nodeframe2.hpp"
#include "nlink_interfaces/msg/linktrack_nodeframe3.hpp"
#include "nlink_interfaces/msg/linktrack_nodeframe4.hpp"
#include "nlink_interfaces/msg/linktrack_nodeframe5.hpp"
#include "nlink_interfaces/msg/linktrack_nodeframe6.hpp"
#include "nlink_interfaces/msg/linktrack_tagframe0.hpp"
#include "nlink_interfaces/msg/linktrack_node_dt_info.hpp"
#include "nutils.h"
#include "protocols.hpp"

using namespace std::chrono_literals;

class NlinkParser : public rclcpp::Node
{
public:
    explicit NlinkParser(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
    ~NlinkParser();

private:
    void read_data_callback_loop();
    void printHexData(const std::string &data);

    // Protocol initialization functions
    void initDataTransmission();
    void initTagFrame0();
    void initNodeFrame0();
    void initNodeFrame1();
    void initNodeFrame2();
    void initNodeFrame3();
    void initNodeFrame4();
    void initNodeFrame5();
    void initNodeFrame6();

    // Data transmission callback
    // void dtCallback(const std_msgs::msg::String::SharedPtr msg);
    void dt_callback(const nlink_interfaces::msg::LinktrackNodeDtInfo::SharedPtr msg);

    // Helper function for array assignment
    template <typename T, size_t N>
    void copyArray(T (&dest)[N], const T (&src)[N])
    {
        std::copy(std::begin(src), std::end(src), std::begin(dest));
    }

    template <typename T, size_t N>
    void copyArray(std::array<T, N> &dest, const T (&src)[N])
    {
        std::copy(std::begin(src), std::end(src), dest.begin());
    }

    // Member variables
    serial::Serial serial_port_;
    rclcpp::TimerBase::SharedPtr read_timer_;
    size_t total_bytes_received_;
    NProtocolExtracter protocol_extraction_;

    // Protocol management
    std::unordered_map<NProtocolBase *, rclcpp::PublisherBase::SharedPtr> publishers_;
    std::vector<std::shared_ptr<NLinkProtocol>> protocols_storage_;

    // ROS2 subscriptions
    // rclcpp::Subscription<std_msgs::msg::String>::SharedPtr dt_sub_;
    rclcpp::Subscription<nlink_interfaces::msg::LinktrackNodeDtInfo>::SharedPtr dt_sub_;
};

NlinkParser::NlinkParser(const rclcpp::NodeOptions &options)
    : Node("nlink_parser", options),
      total_bytes_received_(0)
{
    // Declare parameters with descriptions
    this->declare_parameter<std::string>("port_name", "/dev/ttyCH343USB3");
    this->declare_parameter<int>("baud_rate", 921600);

    // Initialize serial port
    initSerial(&serial_port_, this);

    // Create timer with explicit type
    read_timer_ = this->create_wall_timer(
        1ms,
        std::bind(&NlinkParser::read_data_callback_loop, this));

    // Initialize all protocols
    if (declare_parameter<bool>("enable_data_transmission", true)) {
        initDataTransmission();
    }
    initTagFrame0();
    initNodeFrame0();
    initNodeFrame1();
    initNodeFrame2();
    initNodeFrame3();
    initNodeFrame4();
    initNodeFrame5();
    initNodeFrame6();

    RCLCPP_INFO(this->get_logger(), "Nlink Parser started successfully");
}

NlinkParser::~NlinkParser()
{
    if (serial_port_.isOpen())
    {
        serial_port_.close();
        RCLCPP_INFO(this->get_logger(), "Serial port closed.");
    }
    RCLCPP_INFO(this->get_logger(), "Nlink Parser node shutting down.");
}

void NlinkParser::read_data_callback_loop()
{
    if (!rclcpp::ok())
    {
        return;
    }

    auto available_bytes = serial_port_.available();
    if (available_bytes > 0)
    {
        std::string str_received;
        serial_port_.read(str_received, available_bytes);
        // printHexData(str_received);
        protocol_extraction_.AddNewData(str_received);
        total_bytes_received_ += available_bytes;
    }
}

void NlinkParser::printHexData(const std::string &data)
{
    if (!data.empty())
    {
        std::ostringstream hex_stream;
        hex_stream << "data received: ";
        for (const auto &byte : data)
        {
            hex_stream << std::hex << std::setfill('0') << std::setw(2)
                       << static_cast<int>(static_cast<uint8_t>(byte)) << " ";
        }
        RCLCPP_DEBUG(this->get_logger(), "%s", hex_stream.str().c_str());
    }
}

// void NlinkParser::dtCallback(const std_msgs::msg::String::SharedPtr msg)
// {
//     if (serial_port_.isOpen() && rclcpp::ok())
//     {
//         serial_port_.write(msg->data);
//     }
// }
void NlinkParser::dt_callback(const nlink_interfaces::msg::LinktrackNodeDtInfo::SharedPtr msg)
{
    if (!rclcpp::ok() || !msg)
        return;

    // // 打印接收到的消息信息
    // RCLCPP_INFO(this->get_logger(), "=== DT Test Callback ===");
    // RCLCPP_INFO(this->get_logger(), "ID: %u, System Time: %u", msg->id, msg->system_time);
    // RCLCPP_INFO(this->get_logger(), "Pose - Position: x=%.3f, y=%.3f, z=%.3f",
    //             msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    // RCLCPP_INFO(this->get_logger(), "Pose - Orientation: x=%.3f, y=%.3f, z=%.3f, w=%.3f",
    //             msg->pose.orientation.x, msg->pose.orientation.y,
    //             msg->pose.orientation.z, msg->pose.orientation.w);

    // // 打印距离信息
    // RCLCPP_INFO(this->get_logger(), "Number of nodes with distance: %zu", msg->distances.size());
    // for (size_t i = 0; i < msg->distances.size(); ++i)
    // {
    //     const auto &dist = msg->distances[i];
    //     RCLCPP_INFO(this->get_logger(), "  Node[%zu]: ID=%u, Distance=%.3f",
    //                 i, dist.id, dist.dis);
    // }
    // RCLCPP_INFO(this->get_logger(), "========================\n");

    nlink_interfaces::msg::LinktrackNodeDtInfo original_msg;
    original_msg = *msg;
    rclcpp::Serialization<nlink_interfaces::msg::LinktrackNodeDtInfo> serialization;
    rclcpp::SerializedMessage serialized_msg;
    serialization.serialize_message(&original_msg, &serialized_msg);
    const auto &rcl_serialized = serialized_msg.get_rcl_serialized_message();

    std::vector<uint8_t> tx_data(
        rcl_serialized.buffer,
        rcl_serialized.buffer + rcl_serialized.buffer_length);
        // RCLCPP_INFO(this->get_logger(), "Serial RX buffer size: %zu bytes", tx_data.size());
    if (serial_port_.isOpen())
    {
        serial_port_.write(tx_data);
    }
}

// void NlinkParser::initDataTransmission()
// {
//     dt_sub_ = this->create_subscription<std_msgs::msg::String>(
//         "nlink_linktrack_data_transmission",
//         rclcpp::QoS(1000),
//         std::bind(&NlinkParser::dtCallback, this, std::placeholders::_1));
//     RCLCPP_INFO(this->get_logger(), "Data transmission subscriber initialized");
// }
void NlinkParser::initDataTransmission()
{
    dt_sub_ = this->create_subscription<nlink_interfaces::msg::LinktrackNodeDtInfo>(
        "nlink_linktrack_data_transmission",
        rclcpp::QoS(10),
        std::bind(&NlinkParser::dt_callback, this, std::placeholders::_1));
    RCLCPP_INFO(this->get_logger(), "Data transmission subscriber initialized");
}

void NlinkParser::initTagFrame0()
{
    auto protocol = std::make_shared<NLT_ProtocolTagFrame0>();
    protocol_extraction_.AddProtocol(protocol.get());

    protocol->SetHandleDataCallback([this, protocol_ptr = protocol.get()]
                                    {
        if (!rclcpp::ok()) {
            return;
        }
        
        if (publishers_.find(protocol_ptr) == publishers_.end()) {
            const auto topic = "nlink_linktrack_tagframe0";
            auto publisher = this->create_publisher<nlink_interfaces::msg::LinktrackTagframe0>(
                topic, 
                rclcpp::QoS(200));
            publishers_[protocol_ptr] = publisher;
            RCLCPP_INFO(this->get_logger(), "Advertised topic: %s", topic);
        }

        const auto& data = g_nlt_tagframe0.result;
        auto message = nlink_interfaces::msg::LinktrackTagframe0();

        message.role = data.role;
        message.id = data.id;
        message.local_time = data.local_time;
        message.system_time = data.system_time;
        message.voltage = data.voltage;
        
        copyArray(message.pos_3d, data.pos_3d);
        copyArray(message.eop_3d, data.eop_3d);
        copyArray(message.vel_3d, data.vel_3d);
        copyArray(message.dis_arr, data.dis_arr);
        copyArray(message.imu_gyro_3d, data.imu_gyro_3d);
        copyArray(message.imu_acc_3d, data.imu_acc_3d);
        copyArray(message.angle_3d, data.angle_3d);
        copyArray(message.quaternion, data.quaternion);

        if (auto publisher = std::dynamic_pointer_cast<
            rclcpp::Publisher<nlink_interfaces::msg::LinktrackTagframe0>>(publishers_.at(protocol_ptr))) {
            publisher->publish(message);
        } });

    protocols_storage_.push_back(protocol);
}

void NlinkParser::initNodeFrame0()
{
    auto protocol = std::make_shared<NLT_ProtocolNodeFrame0>();
    protocol_extraction_.AddProtocol(protocol.get());

    protocol->SetHandleDataCallback([this, protocol_ptr = protocol.get()]
                                    {
        if (!rclcpp::ok()) {
            return;
        }
        
        if (publishers_.find(protocol_ptr) == publishers_.end()) {
            const auto topic = "nlink_linktrack_nodeframe0";
            auto publisher = this->create_publisher<nlink_interfaces::msg::LinktrackNodeframe0>(
                topic, 
                rclcpp::QoS(200));
            publishers_[protocol_ptr] = publisher;
            RCLCPP_INFO(this->get_logger(), "Advertised topic: %s", topic);
        }
        
        const auto& data = g_nlt_nodeframe0.result;
        auto message = nlink_interfaces::msg::LinktrackNodeframe0();

        message.role = data.role;
        message.id = data.id;

        message.nodes.resize(data.valid_node_count);
        for (size_t i = 0; i < data.valid_node_count; ++i) {
            auto& msg_node = message.nodes[i];
            const auto node = data.nodes[i];
            
            msg_node.id = node->id;
            msg_node.role = node->role;
            msg_node.data.resize(node->data_length);
            std::copy(node->data, node->data + node->data_length, msg_node.data.begin());
        }

        if (auto publisher = std::dynamic_pointer_cast<
            rclcpp::Publisher<nlink_interfaces::msg::LinktrackNodeframe0>>(publishers_.at(protocol_ptr))) {
            publisher->publish(message);
        } });

    protocols_storage_.push_back(protocol);
}

// 其他initNodeFrame函数遵循相同的模式，这里只展示一个作为示例
void NlinkParser::initNodeFrame1()
{
    auto protocol = std::make_shared<NLT_ProtocolNodeFrame1>();
    protocol_extraction_.AddProtocol(protocol.get());

    protocol->SetHandleDataCallback([this, protocol_ptr = protocol.get()]
                                    {
        if (!rclcpp::ok()) {
            return;
        }
        
        if (publishers_.find(protocol_ptr) == publishers_.end()) {
            const auto topic = "nlink_linktrack_nodeframe1";
            auto publisher = this->create_publisher<nlink_interfaces::msg::LinktrackNodeframe1>(
                topic, 
                rclcpp::QoS(200));
            publishers_[protocol_ptr] = publisher;
            RCLCPP_INFO(this->get_logger(), "Advertised topic: %s", topic);
        }
        
        const auto& data = g_nlt_nodeframe1.result;
        auto message = nlink_interfaces::msg::LinktrackNodeframe1();

        message.role = data.role;
        message.id = data.id;
        message.local_time = data.local_time;
        message.system_time = data.system_time;
        message.voltage = data.voltage;

        message.nodes.resize(data.valid_node_count);
        for (size_t i = 0; i < data.valid_node_count; ++i) {
            auto& msg_node = message.nodes[i];
            const auto node = data.nodes[i];
            
            msg_node.id = node->id;
            msg_node.role = node->role;
            copyArray(msg_node.pos_3d, node->pos_3d);
        }

        if (auto publisher = std::dynamic_pointer_cast<
            rclcpp::Publisher<nlink_interfaces::msg::LinktrackNodeframe1>>(publishers_.at(protocol_ptr))) {
            publisher->publish(message);
        } });

    protocols_storage_.push_back(protocol);
}

// 其他initNodeFrame2-6函数可以按照相同的模式实现
void NlinkParser::initNodeFrame2()
{
    auto protocol = std::make_shared<NLT_ProtocolNodeFrame2>();
    protocol_extraction_.AddProtocol(protocol.get());

    protocol->SetHandleDataCallback([this, protocol_ptr = protocol.get()]
                                    {
        if (!rclcpp::ok()) {
            return;
        }
        
        if (publishers_.find(protocol_ptr) == publishers_.end()) {
            const auto topic = "nlink_linktrack_nodeframe2";
            auto publisher = this->create_publisher<nlink_interfaces::msg::LinktrackNodeframe2>(
                topic, 
                rclcpp::QoS(200));
            publishers_[protocol_ptr] = publisher;
            RCLCPP_INFO(this->get_logger(), "Advertised topic: %s", topic);
        }
        
        const auto& data = g_nlt_nodeframe2.result;
        auto message = nlink_interfaces::msg::LinktrackNodeframe2();

        message.role = data.role;
        message.id = data.id;
        message.local_time = data.local_time;
        message.system_time = data.system_time;
        message.voltage = data.voltage;
        
        copyArray(message.pos_3d, data.pos_3d);
        copyArray(message.eop_3d, data.eop_3d);
        copyArray(message.vel_3d, data.vel_3d);
        copyArray(message.imu_gyro_3d, data.imu_gyro_3d);
        copyArray(message.imu_acc_3d, data.imu_acc_3d);
        copyArray(message.angle_3d, data.angle_3d);
        copyArray(message.quaternion, data.quaternion);

        message.nodes.resize(data.valid_node_count);
        for (size_t i = 0; i < data.valid_node_count; ++i) {
            auto& msg_node = message.nodes[i];
            const auto node = data.nodes[i];
            
            msg_node.id = node->id;
            msg_node.role = node->role;
            msg_node.dis = node->dis;
            msg_node.fp_rssi = node->fp_rssi;
            msg_node.rx_rssi = node->rx_rssi;
        }

        if (auto publisher = std::dynamic_pointer_cast<
            rclcpp::Publisher<nlink_interfaces::msg::LinktrackNodeframe2>>(publishers_.at(protocol_ptr))) {
            publisher->publish(message);
        } });

    protocols_storage_.push_back(protocol);
}

void NlinkParser::initNodeFrame3()
{
    auto protocol = std::make_shared<NLT_ProtocolNodeFrame3>();
    protocol_extraction_.AddProtocol(protocol.get());

    protocol->SetHandleDataCallback([this, protocol_ptr = protocol.get()]
                                    {
        if (!rclcpp::ok()) {
            return;
        }
        
        if (publishers_.find(protocol_ptr) == publishers_.end()) {
            const auto topic = "nlink_linktrack_nodeframe3";
            auto publisher = this->create_publisher<nlink_interfaces::msg::LinktrackNodeframe3>(
                topic, 
                rclcpp::QoS(200));
            publishers_[protocol_ptr] = publisher;
            RCLCPP_INFO(this->get_logger(), "Advertised topic: %s", topic);
        }
        
        const auto& data = g_nlt_nodeframe3.result;
        auto message = nlink_interfaces::msg::LinktrackNodeframe3();

        message.role = data.role;
        message.id = data.id;
        message.local_time = data.local_time;
        message.system_time = data.system_time;
        message.voltage = data.voltage;

        message.nodes.resize(data.valid_node_count);
        for (size_t i = 0; i < data.valid_node_count; ++i) {
            auto& msg_node = message.nodes[i];
            const auto node = data.nodes[i];
            
            msg_node.id = node->id;
            msg_node.role = node->role;
            msg_node.dis = node->dis;
            msg_node.fp_rssi = node->fp_rssi;
            msg_node.rx_rssi = node->rx_rssi;
        }

        if (auto publisher = std::dynamic_pointer_cast<
            rclcpp::Publisher<nlink_interfaces::msg::LinktrackNodeframe3>>(publishers_.at(protocol_ptr))) {
            publisher->publish(message);
        } });

    protocols_storage_.push_back(protocol);
}

void NlinkParser::initNodeFrame4()
{
    auto protocol = std::make_shared<NLT_ProtocolNodeFrame4>();
    protocol_extraction_.AddProtocol(protocol.get());

    protocol->SetHandleDataCallback([this, protocol_ptr = protocol.get()]
                                    {
        if (!rclcpp::ok()) {
            return;
        }
        
        if (publishers_.find(protocol_ptr) == publishers_.end()) {
            const auto topic = "nlink_linktrack_nodeframe4";
            auto publisher = this->create_publisher<nlink_interfaces::msg::LinktrackNodeframe4>(
                topic, 
                rclcpp::QoS(200));
            publishers_[protocol_ptr] = publisher;
            RCLCPP_INFO(this->get_logger(), "Advertised topic: %s", topic);
        }
        
        const auto& data = g_nlt_nodeframe4.result;
        auto message = nlink_interfaces::msg::LinktrackNodeframe4();

        message.role = data.role;
        message.id = data.id;
        message.local_time = data.local_time;
        message.system_time = data.system_time;
        message.voltage = data.voltage;

        message.tags.resize(data.tag_count);
        for (int i = 0; i < data.tag_count; ++i) {
            auto& msg_tag = message.tags[i];
            const auto tag = data.tags[i];
            
            msg_tag.id = tag->id;
            msg_tag.voltage = tag->voltage;
            
            msg_tag.anchors.resize(tag->anchor_count);
            for (int j = 0; j < tag->anchor_count; ++j) {
                auto& msg_anchor = msg_tag.anchors[j];
                const auto anchor = tag->anchors[j];
                
                msg_anchor.id = anchor->id;
                msg_anchor.dis = anchor->dis;
            }
        }

        if (auto publisher = std::dynamic_pointer_cast<
            rclcpp::Publisher<nlink_interfaces::msg::LinktrackNodeframe4>>(publishers_.at(protocol_ptr))) {
            publisher->publish(message);
        } });

    protocols_storage_.push_back(protocol);
}

void NlinkParser::initNodeFrame5()
{
    auto protocol = std::make_shared<NLT_ProtocolNodeFrame5>();
    protocol_extraction_.AddProtocol(protocol.get());

    protocol->SetHandleDataCallback([this, protocol_ptr = protocol.get()]
                                    {
        if (!rclcpp::ok()) {
            return;
        }
        
        if (publishers_.find(protocol_ptr) == publishers_.end()) {
            const auto topic = "nlink_linktrack_nodeframe5";
            auto publisher = this->create_publisher<nlink_interfaces::msg::LinktrackNodeframe5>(
                topic, 
                rclcpp::QoS(200));
            publishers_[protocol_ptr] = publisher;
            RCLCPP_INFO(this->get_logger(), "Advertised topic: %s", topic);
        }
        
        const auto& data = g_nlt_nodeframe5.result;
        auto message = nlink_interfaces::msg::LinktrackNodeframe5();

        message.role = data.role;
        message.id = data.id;
        message.local_time = data.local_time;
        message.system_time = data.system_time;
        message.voltage = data.voltage;

        message.nodes.resize(data.valid_node_count);
        for (size_t i = 0; i < data.valid_node_count; ++i) {
            auto& msg_node = message.nodes[i];
            const auto node = data.nodes[i];
            
            msg_node.id = node->id;
            msg_node.role = node->role;
            msg_node.dis = node->dis;
            msg_node.fp_rssi = node->fp_rssi;
            msg_node.rx_rssi = node->rx_rssi;
        }

        if (auto publisher = std::dynamic_pointer_cast<
            rclcpp::Publisher<nlink_interfaces::msg::LinktrackNodeframe5>>(publishers_.at(protocol_ptr))) {
            publisher->publish(message);
        } });

    protocols_storage_.push_back(protocol);
}

void NlinkParser::initNodeFrame6()
{
    auto protocol = std::make_shared<NLT_ProtocolNodeFrame6>();
    protocol_extraction_.AddProtocol(protocol.get());

    protocol->SetHandleDataCallback([this, protocol_ptr = protocol.get()]
                                    {
        if (!rclcpp::ok()) {
            return;
        }
        
        if (publishers_.find(protocol_ptr) == publishers_.end()) {
            const auto topic = "nlink_linktrack_nodeframe6";
            auto publisher = this->create_publisher<nlink_interfaces::msg::LinktrackNodeframe6>(
                topic, 
                rclcpp::QoS(200));
            publishers_[protocol_ptr] = publisher;
            RCLCPP_INFO(this->get_logger(), "Advertised topic: %s", topic);
        }
        
        const auto& data = g_nlt_nodeframe6.result;
        auto message = nlink_interfaces::msg::LinktrackNodeframe6();

        message.role = data.role;
        message.id = data.id;

        message.nodes.resize(data.valid_node_count);
        for (size_t i = 0; i < data.valid_node_count; ++i) {
            auto& msg_node = message.nodes[i];
            const auto node = data.nodes[i];
            
            msg_node.id = node->id;
            msg_node.role = node->role;
            msg_node.data.resize(node->data_length);
            std::copy(node->data, node->data + node->data_length, msg_node.data.begin());
        }

        if (auto publisher = std::dynamic_pointer_cast<
            rclcpp::Publisher<nlink_interfaces::msg::LinktrackNodeframe6>>(publishers_.at(protocol_ptr))) {
            publisher->publish(message);
        } });

    protocols_storage_.push_back(protocol);
}
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<NlinkParser>();
    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}
