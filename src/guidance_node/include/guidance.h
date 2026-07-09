#ifndef GUIDANCE_H
#define GUIDANCE_H

#include <rclcpp/rclcpp.hpp>
#include <pid.h>
#include <utils/msg/cmd_vel.hpp>
#include <utils/msg/pose_robot.hpp>
#include <utils/msg/waypoints.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <vector>
#include <utility>

#define PI 3.14159265358979323846

extern rclcpp::Node::SharedPtr g_guidance_node;

double x;
double y;
double roll;
double pitch;

double alpha_k;
double s_k_1;
double cross_track;
double long_track;
double delta;
double delta_max;
double delta_min;
double target_heading;
double heading_error;

double angular_z;
double linear_x;
double dist_to_goal;
double perc_dist;
double LINEAR_SPEED;
double ANGULAR_SPEED;
double GOAL_RADIUS;
double GOAL_RADIUS_GOAL;
double MAX_LINEAR_SPEED, min_speed;
double MAX_ANGULAR_SPEED;
float cycle;
float KD;
double filtered_linear_x;
double filtered_angular_z;
int cnt;
int drive, direct;
float theta;
std::vector<std::pair<double, double>> wp;
std::vector<bool> wp_is_home;
bool has_published_arrival;

rclcpp::TimerBase::SharedPtr loopControl;
rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan;
rclcpp::Subscription<utils::msg::Waypoints>::SharedPtr sub_wp;
rclcpp::Publisher<utils::msg::CmdVel>::SharedPtr pub;
rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_amcl;

#endif
