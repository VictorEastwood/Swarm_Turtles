#include "init_serial.h"

#include <rclcpp/rclcpp.hpp>

#include <string>

/*
void enumerate_ports() {
  auto devices_found = serial::list_ports();
  auto iter = devices_found.begin();
  while (iter != devices_found.end()) {
    serial::PortInfo device = *iter++;

    printf("(%s, %s, %s)\n", device.port.c_str(), device.description.c_str(),
           device.hardware_id.c_str());
  }
  std::string test;
  test.clear();
}
*/

void initSerial(serial::Serial *serial, rclcpp::Node* node) {
  try {
    std::string port_name;
    int baud_rate;

    if (node) {
      // ROS2参数获取方式
      port_name = node->get_parameter("port_name").as_string();
      baud_rate = node->get_parameter("baud_rate").as_int();
    } else {
      // 使用默认值
      port_name = "/dev/ttyCH343USB3";
      baud_rate = 921600;
    }

    serial->setPort(port_name);
    serial->setBaudrate(static_cast<uint32_t>(baud_rate));
    
    auto logger = node ? node->get_logger() : rclcpp::get_logger("init_serial");
    RCLCPP_INFO(logger, "try to open serial port with %s,%d", port_name.data(), baud_rate);
    
    auto timeout = serial::Timeout::simpleTimeout(10);
    // without setTimeout,serial can not write any data
    // https://stackoverflow.com/questions/52048670/can-read-but-cannot-write-serial-ports-on-ubuntu-16-04/52051660?noredirect=1#comment91056825_52051660
    serial->setTimeout(timeout);
    serial->open();

    if (serial->isOpen()) {
      RCLCPP_INFO(logger, "Serial port opened successfully, waiting for data.");
    } else {
      RCLCPP_ERROR(logger, "Failed to open serial port, please check and retry.");
      exit(EXIT_FAILURE);
    }
  } catch (const std::exception &e) {
    auto logger = node ? node->get_logger() : rclcpp::get_logger("init_serial");
    RCLCPP_ERROR(logger, "Unhandled Exception: %s", e.what());
    exit(EXIT_FAILURE);
  }
}

// 保持向后兼容的版本（不推荐使用）
void initSerial(serial::Serial *serial) {
  initSerial(serial, nullptr);
}
