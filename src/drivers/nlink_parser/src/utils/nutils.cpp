#include "nutils.h"

#include <rclcpp/rclcpp.hpp>

void TopicAdvertisedTip(const char *topic) {
  RCLCPP_INFO(rclcpp::get_logger("nutils"), 
              "%s has been advertised, use 'ros2 topic "
              "echo /%s' to view the data",
              topic, topic);
}