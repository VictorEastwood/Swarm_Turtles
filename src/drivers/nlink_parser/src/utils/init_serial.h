#ifndef INITSERIAL_H
#define INITSERIAL_H

#include <serial/serial.h>
#include <rclcpp/rclcpp.hpp>

// 主要函数：需要传入Node指针来获取参数和日志
void initSerial(serial::Serial *serial, rclcpp::Node* node);

// 向后兼容版本：不推荐使用，因为无法获取节点参数
void initSerial(serial::Serial *serial);

#endif // INITSERIAL_H