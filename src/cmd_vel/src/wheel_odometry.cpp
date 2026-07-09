#include "wheel_odometry.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cmath>

#define PI 3.14159265358979323846

static constexpr double WHEEL_BASE = 0.57;
static constexpr double DT_MAX = 0.2;

double normalizeAngle(double a)
{
    return atan2(sin(a), cos(a));
}

void updateWheelOdometry(float vel_left, float vel_right,
                          const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr & wheel_odom_pub,
                          rclcpp::Time & last_time,
                          const rclcpp::Clock::SharedPtr & clock)
{
    std::lock_guard<std::mutex> lock(wheel_odom_mutex);

    double v_l = -vel_left  / 20.0;
    double v_r =  vel_right / 20.0;

    if (std::abs(v_l) < 1e-3) v_l = 0.0;
    if (std::abs(v_r) < 1e-3) v_r = 0.0;

    rclcpp::Time now = clock->now();
    double dt = (now - last_time).seconds();
    if (dt <= 0.0 || !std::isfinite(dt)) dt = 1e-3;
    if (dt > DT_MAX) dt = DT_MAX;
    last_time = now;

    double v     = (v_r + v_l) / 2.0;
    double omega = (v_r - v_l) / WHEEL_BASE;

    double yaw_old = wheel_yaw;

    if (std::abs(omega) < 5e-3) {
        x += static_cast<float>(v * cos(yaw_old) * dt);
        y += static_cast<float>(v * sin(yaw_old) * dt);
    } else {
        double r = v / omega;
        x += static_cast<float>(r * (sin(yaw_old + omega * dt) - sin(yaw_old)));
        y += static_cast<float>(-r * (cos(yaw_old + omega * dt) - cos(yaw_old)));
    }

    wheel_yaw = static_cast<float>(normalizeAngle(yaw_old + omega * dt));

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = now;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_footprint";

    odom.pose.pose.position.x = x;
    odom.pose.pose.position.y = y;
    tf2::Quaternion q;
    q.setRPY(0, 0, wheel_yaw);
    odom.pose.pose.orientation = tf2::toMsg(q);

    odom.twist.twist.linear.x  = v;
    odom.twist.twist.linear.y = 0.0;
    odom.twist.twist.angular.z = omega;

    for (int i = 0; i < 36; i++) odom.pose.covariance[i] = 0.0;
    odom.pose.covariance[0]  = 0.05;
    odom.pose.covariance[7]  = 0.05;
    odom.pose.covariance[35] = 0.5;

    for (int i = 0; i < 36; i++) odom.twist.covariance[i] = 0.0;
    odom.twist.covariance[0]  = 0.2;
    odom.twist.covariance[35] = 1.0;

    wheel_odom_pub->publish(odom);
}
