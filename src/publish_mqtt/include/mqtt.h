#ifndef MQTT_H
#define MQTT_H
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <utils/msg/pose_robot.hpp>
#include <utils/msg/cmd_vel.hpp>
#define PI 3.14159265358979323846

extern rclcpp::Node::SharedPtr g_mqtt_node;

rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_pose;
rclcpp::Subscription<utils::msg::PoseRobot>::SharedPtr sub_yaw;
rclcpp::Subscription<utils::msg::CmdVel>::SharedPtr sub_vel;
rclcpp::TimerBase::SharedPtr loopMqtt;
double theta;
double vel_right, vel_left;
double pos_x,pos_y;
#endif
