#include "micovio_driver/decoder.hpp"
#include "micovio_driver/serial_port.hpp"
#include <rclcpp/rclcpp.hpp>
#include <poll.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

namespace micovio_driver
{
class MicoVioDriver : public rclcpp::Node
{
public:
  MicoVioDriver() : Node("micovio_driver")
  {
    port_ = declare_parameter<std::string>("port", "/dev/ttyCH343USB1");
    baud_ = declare_parameter<int>("baud_rate", 921600);
    const auto topic = declare_parameter<std::string>("topic", "/fmu/out/vehicle_odometry");
    const auto odom_topic = declare_parameter<std::string>("odometry_topic", "/Odometry");
    system_id_ = declare_parameter<int>("system_id", -1);
    component_id_ = declare_parameter<int>("component_id", -1);
    if (port_.empty() || topic.empty() || odom_topic.empty() || topic == odom_topic ||
      system_id_ < -1 || system_id_ > 255 ||
      component_id_ < -1 || component_id_ > 255 ||
      (baud_ != 115200 && baud_ != 230400 && baud_ != 460800 && baud_ != 921600))
    {throw std::invalid_argument("invalid port/topic/baud_rate/source ID parameter");}
    publisher_ = create_publisher<VehicleOdometry>(topic, rclcpp::SensorDataQoS());
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic, rclcpp::QoS(10));
    stats_timer_ = create_wall_timer(std::chrono::seconds(5), [this]() {
      RCLCPP_INFO(
        get_logger(), "connected=%d bytes=%llu frames=%llu invalid=%llu odometry=%llu",
        connected_.load(), static_cast<unsigned long long>(bytes_.load()),
        static_cast<unsigned long long>(frames_.load()),
        static_cast<unsigned long long>(invalid_.load()),
        static_cast<unsigned long long>(published_.load()));
    });
    RCLCPP_INFO(get_logger(), "%s %d 8N1 -> %s (VehicleOdometry), %s (Odometry)",
      port_.c_str(), baud_, topic.c_str(), odom_topic.c_str());
    worker_ = std::thread([this]() {receive_loop();});
  }

  ~MicoVioDriver() override
  {
    stopping_ = true;
    if (worker_.joinable()) {worker_.join();}
  }

private:
  static uint64_t receipt_time_us()
  {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count());
  }

  void handle_message(const mavlink_message_t & message)
  {
    if ((system_id_ >= 0 && static_cast<int>(message.sysid) != system_id_) ||
      (component_id_ >= 0 && static_cast<int>(message.compid) != component_id_) ||
      message.msgid != MAVLINK_MSG_ID_ODOMETRY) {return;}
    mavlink_odometry_t input{};
    mavlink_msg_odometry_decode(&message, &input);
    const auto stamp = now();
    const auto output = convert_odometry(input, receipt_time_us());
    if (published_ == 0) {
      RCLCPP_INFO(get_logger(),
        "First ODOMETRY sys=%u comp=%u pose_frame=%u velocity_frame=%u source_time=%llu",
        message.sysid, message.compid, input.frame_id, input.child_frame_id,
        static_cast<unsigned long long>(input.time_usec));
    }
    if (output.pose_frame == VehicleOdometry::POSE_FRAME_UNKNOWN) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Unsupported pose frame or invalid position: MAV_FRAME=%u", input.frame_id);
    }
    publisher_->publish(output);
    ++published_;
    if (auto odom = ros_odometry(input)) {
      odom->header.stamp = stamp;
      odom_pub_->publish(*odom);
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Skipping invalid MicoVIO pose (frame=%u quality=%d)", input.frame_id, input.quality);
    }
  }

  void receive_loop()
  {
    SerialPort serial;
    Decoder decoder;
    std::array<uint8_t, 4096> buffer{};
    while (!stopping_ && rclcpp::ok()) {
      try {
        if (serial.fd() < 0) {
          serial.open(port_, baud_);
          decoder.reset();  // Only reconnect, never an ordinary read boundary or timeout.
          connected_ = true;
          RCLCPP_INFO(get_logger(), "Serial connected: %s", port_.c_str());
        }
        pollfd descriptor{serial.fd(), POLLIN, 0};
        const int ready = ::poll(&descriptor, 1, 100);
        if (ready < 0) {
          if (errno == EINTR) {continue;}
          throw std::runtime_error(std::string("poll: ") + std::strerror(errno));
        }
        if (ready == 0) {continue;}
        // Drain bytes even when POLLHUP is also set; only then reconnect.
        if (descriptor.revents & POLLIN) {
          while (!stopping_) {
            const auto count = ::read(serial.fd(), buffer.data(), buffer.size());
            if (count > 0) {
              bytes_ += static_cast<uint64_t>(count);
              decoder.feed(buffer.data(), static_cast<std::size_t>(count),
                [this](const mavlink_message_t & message) {handle_message(message);});
              frames_ = decoder.valid_frames();
              invalid_ = decoder.invalid_frames();
            } else if (count == 0 || errno == EAGAIN || errno == EWOULDBLOCK) {
              break;
            } else if (errno != EINTR) {
              throw std::runtime_error(std::string("read: ") + std::strerror(errno));
            }
          }
        }
        if (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) {
          throw std::runtime_error("serial disconnected/poll error");
        }
      } catch (const std::exception & error) {
        connected_ = false;
        serial.close();
        RCLCPP_WARN(get_logger(), "%s; retry in 1 s", error.what());
        for (int i = 0; i < 10 && !stopping_ && rclcpp::ok(); ++i) {
          std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
      }
    }
    connected_ = false;
  }

  std::string port_;
  int baud_{}, system_id_{}, component_id_{};
  std::atomic<bool> stopping_{false}, connected_{false};
  std::atomic<uint64_t> bytes_{0}, frames_{0}, invalid_{0}, published_{0};
  rclcpp::Publisher<VehicleOdometry>::SharedPtr publisher_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::TimerBase::SharedPtr stats_timer_;
  std::thread worker_;
};
}  // namespace micovio_driver

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<micovio_driver::MicoVioDriver>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("micovio_driver"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
