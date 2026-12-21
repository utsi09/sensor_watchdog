#pragma once

#include "rclcpp/rclcpp.hpp"
#include <string.h>
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "std_msgs/msg/string.hpp"
#include <chrono>

enum class health_conditions{
    NONE,
    NO_PUBLISHER,
    NO_FIRST_DATA,
    DATA_TIMEOUT,
    LOW_FREQUENCY,
    STAMP_FROZEN,
    DATA_STALE
};

