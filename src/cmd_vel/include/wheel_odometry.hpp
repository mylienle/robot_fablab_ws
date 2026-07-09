#pragma once

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <mutex>

extern float x;
extern float y;
extern float wheel_yaw;
extern std::mutex wheel_odom_mutex;

double normalizeAngle(double a);

void updateWheelOdometry(
    float vel_left,
    float vel_right,
    const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr & wheel_odom_pub,
    rclcpp::Time & last_time,
    const rclcpp::Clock::SharedPtr & clock);
