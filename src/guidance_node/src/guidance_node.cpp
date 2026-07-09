
#include <guidance.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <algorithm>
#include <math.h>
#include <string>
#include <cstdlib>
#include <vector>
#include <sstream>
#include <utility>
#include "guidance.h"
#include "pid.h"

rclcpp::Node::SharedPtr g_guidance_node;

PID pid_controller;

bool is_home = false;

double alpha_k = 0.0;
double s_k_1 = 0.0;
double cross_track = 0.0;
double long_track = 0.0;
double delta = 0.0;
double delta_max = 0.8;
double delta_min = 0.5;
double target_heading = 0.0;
double heading_error = 0.0;
double angular_z = 0.0;
double linear_x = 0.0;
double dist_to_goal = 0.0;
double perc_dist = 0.0;
double LINEAR_SPEED = 0.0;
double ANGULAR_SPEED = 0.0;
double GOAL_RADIUS = 0.0;
double GOAL_RADIUS_GOAL = 0.0;
double MAX_LINEAR_SPEED = 0.0, min_speed = 0.0;
double MAX_ANGULAR_SPEED = 0.0;
float cycle = 0.1f;
float KD = 0.0f;
double filtered_linear_x = 0.0;
double filtered_angular_z = 0.0;
int cnt = 0;
int drive = 1, direct = 1;
float theta = 0.0f;
double x = 0.0;
double y = 0.0;
double roll = 0.0;
double pitch = 0.0;
std::vector<std::pair<double, double>> wp;
std::vector<bool> wp_is_home;
bool has_published_arrival = false;

rclcpp::TimerBase::SharedPtr loopControl;
rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan;
rclcpp::Subscription<utils::msg::Waypoints>::SharedPtr sub_wp;
rclcpp::Publisher<utils::msg::CmdVel>::SharedPtr pub;
rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_amcl;

double low_pass_filter(double pre_value, double new_value, double alpha = 0.2){
    return alpha * new_value + (1 - alpha) * pre_value;
}

float get_heading (double x1, double y1, double x2, double y2){
    return atan2( y2 - y1, x2 - x1);
}

double normalize_angle(double angle) {
    angle = fmod(angle + PI, 2.0 * PI);
    if (angle < 0)
        angle += 2.0 * PI;
    return angle - PI;
}

double limit(double value, double min_val, double max_val)
{
    if (value < min_val) return min_val;
    else if (value > max_val) return max_val;
    else return value;
}

void control_los(float goal_x, float goal_y, float previous_x, float previous_y) {
    alpha_k = get_heading(previous_x, previous_y, goal_x, goal_y);
    s_k_1 = (goal_x - previous_x) * cos(alpha_k) + (goal_y - previous_y) * sin(alpha_k);

    cross_track = (-(x - previous_x) * sin(alpha_k) + (y - previous_y) * cos(alpha_k)) * direct;
    long_track = (x - previous_x) * cos(alpha_k) + (y - previous_y) * sin(alpha_k);
    delta = (delta_max - delta_min) * exp(-0.7 * fabs(cross_track)) + delta_min;

        static double prev_target_heading = 0.0;
        double target_heading_raw = normalize_angle(alpha_k + atan(-cross_track/delta));
        double alpha = 0.8;
        target_heading = low_pass_filter(prev_target_heading, target_heading_raw, alpha);
        target_heading = normalize_angle(target_heading);
        prev_target_heading = target_heading;

        heading_error  = normalize_angle(target_heading - theta);

    filtered_angular_z = pid_controller.pid(heading_error, ANGULAR_SPEED, KD, g_guidance_node->get_clock());
    filtered_angular_z = limit(filtered_angular_z, -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED);

    dist_to_goal = abs(s_k_1 - long_track);
    perc_dist = abs(s_k_1 - long_track)/s_k_1;

    if (cnt == 0) {
        if (fabs(heading_error) > 0.5) {
            linear_x = 0.0;
        } else if (fabs(heading_error) > 0.1) {
            linear_x = limit(MAX_LINEAR_SPEED * exp(-3 * fabs(heading_error)), min_speed, MAX_LINEAR_SPEED);
        } else {
            linear_x = limit(LINEAR_SPEED * perc_dist, min_speed, MAX_LINEAR_SPEED);
        }
    } else {
        if (fabs(heading_error) > 0.5) {
            linear_x = limit(MAX_LINEAR_SPEED * exp(-3 * fabs(heading_error)), min_speed, MAX_LINEAR_SPEED);
        } else {
            linear_x = limit(LINEAR_SPEED * perc_dist, min_speed, MAX_LINEAR_SPEED);
        }
    }
    filtered_angular_z = low_pass_filter(angular_z, filtered_angular_z);
    angular_z = filtered_angular_z;

    const double L = 0.57;
    double v_max = MAX_LINEAR_SPEED;
    double v = linear_x;
    double omega = angular_z;
    double kappa = 0.0;
    if (fabs(v) > 1e-6) {
        kappa = omega / fabs(v);
    } else {
        kappa = 0.0;
    }
    double v_limit = v_max / (1.0 + (L/2.0)*fabs(kappa));
    if (fabs(v) > v_limit) {
        v = (v > 0) ? v_limit : -v_limit;
        RCLCPP_INFO(g_guidance_node->get_logger(),
            "[LOS] linear_x=%.4f, angular_z=%.4f, kappa=%.4f, v_limit=%.4f",
            linear_x, angular_z, kappa, v_limit);
    }
    linear_x = v;
}

double calc_adaptive_radius(size_t k, const std::vector<std::pair<double, double>>& wp_local, double L) {
    if (k == 0 || k + 1 >= wp_local.size()) return 1.5 * L;
    double alpha_k_local = atan2(wp_local[k+1].second - wp_local[k].second, wp_local[k+1].first - wp_local[k].first);
    double alpha_km1 = atan2(wp_local[k].second  - wp_local[k-1].second, wp_local[k].first - wp_local[k-1].first);
    double delta_alpha = normalize_angle(alpha_k_local - alpha_km1);
    return (3.0 * fabs(delta_alpha) + 1.5) * L;
}

void tranfer_wp() {
    RCLCPP_INFO_THROTTLE(g_guidance_node->get_logger(), *g_guidance_node->get_clock(), 2000,
        "=== tranfer_wp DEBUG === wp.size=%zu, cnt=%d, robot=(%.2f, %.2f)", wp.size(), cnt, x, y);

    const double L = 0.57;

    if (wp.size() == 0) {
        RCLCPP_WARN_THROTTLE(g_guidance_node->get_logger(), *g_guidance_node->get_clock(), 5000,
            "No waypoints received yet!");
        linear_x = 0.0;
        angular_z = 0.0;
        return;
    }

    if (wp.size() == 1) {
        RCLCPP_WARN_THROTTLE(g_guidance_node->get_logger(), *g_guidance_node->get_clock(), 5000,
            "Only 1 waypoint! Need at least 2 for navigation. Current wp[0]=(%.2f, %.2f)",
            wp[0].first, wp[0].second);
        linear_x = 0.0;
        angular_z = 0.0;
        return;
    }

    if (cnt + 1 >= (wp.size())) {
        linear_x = 0.0;
        angular_z = 0.0;
        is_home = true;
    }
    else {
        control_los(wp[cnt+1].first, wp[cnt+1].second, wp[cnt].first, wp[cnt].second);
    }

    const bool approaching_final_goal =
        wp.size() >= 2 && (static_cast<size_t>(cnt + 1) == wp.size() - 1);
    const double goal_radius_eff =
        approaching_final_goal ? GOAL_RADIUS_GOAL : GOAL_RADIUS;

    if (dist_to_goal <= goal_radius_eff && (cnt != 0 || fabs(heading_error) < 0.2)) {
        cnt +=1;

        if (cnt + 1 >= static_cast<int>(wp.size())) {
            if (!has_published_arrival) {
                RCLCPP_WARN(g_guidance_node->get_logger(), "========================================");
                RCLCPP_WARN(g_guidance_node->get_logger(), "REACHED FINAL DESTINATION");
                RCLCPP_WARN(g_guidance_node->get_logger(), "Publishing arrival status to MQTT...");
                RCLCPP_WARN(g_guidance_node->get_logger(), "========================================");

                std::string script_dir = ament_index_cpp::get_package_share_directory("mqtt_bridge") + "/scripts";
                std::string script_path = "cd \"" + script_dir + "\" && python3 publish_arrival.py";
                int result = system(script_path.c_str());

                if (result == 0) {
                    RCLCPP_WARN(g_guidance_node->get_logger(), "Successfully published arrival status to MQTT");
                } else {
                    RCLCPP_ERROR(g_guidance_node->get_logger(), "Failed to publish arrival status (exit code: %d)", result);
                }

                has_published_arrival = true;

                RCLCPP_WARN(g_guidance_node->get_logger(), "========================================");
                RCLCPP_WARN(g_guidance_node->get_logger(), "Robot stopped - Ready for new waypoints!");
                RCLCPP_WARN(g_guidance_node->get_logger(), "Current position: (%.3f, %.3f)", x, y);
                RCLCPP_WARN(g_guidance_node->get_logger(), "========================================");
            }

            linear_x = 0.0;
            angular_z = 0.0;
        }
    }
}

void CallBackPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg){
    x = msg->pose.pose.position.x;
    y = msg->pose.pose.position.y;
    double orientation_x = msg->pose.pose.orientation.x;
    double orientation_y = msg->pose.pose.orientation.y;
    double orientation_z = msg->pose.pose.orientation.z;
    double orientation_w = msg->pose.pose.orientation.w;

    tf2::Quaternion q(orientation_x, orientation_y, orientation_z, orientation_w);
    double roll_local, pitch_local, amcl_yaw;
    tf2::Matrix3x3(q).getRPY(roll_local, pitch_local, amcl_yaw);
    theta = static_cast<float>(amcl_yaw);
}

void CallBackWp(const utils::msg::Waypoints::SharedPtr msg) {
    if (has_published_arrival && wp.size() > 0) {
        RCLCPP_WARN(g_guidance_node->get_logger(), "========================================");
        RCLCPP_WARN(g_guidance_node->get_logger(), "NEW MISSION DETECTED - Resetting all waypoints!");
        RCLCPP_WARN(g_guidance_node->get_logger(), "========================================");
        wp.clear();
        cnt = 0;
        has_published_arrival = false;
        linear_x = 0.0;
        angular_z = 0.0;
    }

    if (wp.size() == 0) {
        double current_x = x;
        double current_y = y;
        wp.push_back({current_x, current_y});
        RCLCPP_WARN(g_guidance_node->get_logger(),
            "Added STARTING position as wp[0]: (%.3f, %.3f)", current_x, current_y);

        has_published_arrival = false;
        is_home = false;
    }

    wp.push_back({msg->direction_x, msg->direction_y});
    RCLCPP_INFO(g_guidance_node->get_logger(),
        "Received waypoint #%zu: (%.3f, %.3f)", wp.size()-1, msg->direction_x, msg->direction_y);

    RCLCPP_INFO(g_guidance_node->get_logger(), "    Total waypoints: %zu", wp.size());
    for (size_t i = 0; i < wp.size(); i++) {
        if (i == 0) {
            RCLCPP_INFO(g_guidance_node->get_logger(),
                "      wp[%zu] = (%.3f, %.3f) <- STARTING POSITION", i, wp[i].first, wp[i].second);
        } else {
            RCLCPP_INFO(g_guidance_node->get_logger(),
                "      wp[%zu] = (%.3f, %.3f) <- GOAL", i, wp[i].first, wp[i].second);
        }
    }
}

void ControlVel(){
    utils::msg::CmdVel cmd;
    tranfer_wp();

    const double L = 0.57;
    double v_max = MAX_LINEAR_SPEED;
    double v = linear_x;
    double omega = angular_z;
    double kappa = 0.0;
    if (fabs(v) > 1e-6) {
        kappa = omega / fabs(v);
    } else {
        kappa = 0.0;
    }
    double v_limit = v_max / (1.0 + (L/2.0)*fabs(kappa));
    if (fabs(v) > v_limit) {
        v = (v > 0) ? v_limit : -v_limit;
    }
    linear_x = v;

    cmd.v_left = -(linear_x - (angular_z * L / 2)) * drive;
    cmd.v_right = (linear_x + (angular_z * L / 2)) * drive;

    if (!is_home){
        pub->publish(cmd);
    }
}

int main(int argc, char **argv){
    rclcpp::init(argc, argv);
    g_guidance_node = rclcpp::Node::make_shared("Guidance_node");

    g_guidance_node->declare_parameter("linear_speed", 0.3);
    g_guidance_node->declare_parameter("angular_speed", 0.5);
    g_guidance_node->declare_parameter("goal_radius", 0.3);
    g_guidance_node->declare_parameter("goal_radius_goal", 0.3);
    g_guidance_node->declare_parameter("cycle", 0.1);
    g_guidance_node->declare_parameter("linear_speed_max", 0.5);
    g_guidance_node->declare_parameter("angular_speed_max", 1.0);
    g_guidance_node->declare_parameter("KD", 0.7);
    g_guidance_node->declare_parameter("drive", 1);
    g_guidance_node->declare_parameter("min_speed_linear", 0.15);
    g_guidance_node->declare_parameter("direct", 1);
    g_guidance_node->declare_parameter("waypoint_mode", 1);
    g_guidance_node->declare_parameter("waypoints_topic", "waypoints");
    g_guidance_node->declare_parameter("waypoints_x", "");
    g_guidance_node->declare_parameter("waypoints_y", "");

    LINEAR_SPEED = g_guidance_node->get_parameter("linear_speed").as_double();
    ANGULAR_SPEED = g_guidance_node->get_parameter("angular_speed").as_double();
    GOAL_RADIUS = g_guidance_node->get_parameter("goal_radius").as_double();
    GOAL_RADIUS_GOAL = g_guidance_node->get_parameter("goal_radius_goal").as_double();
    cycle = static_cast<float>(g_guidance_node->get_parameter("cycle").as_double());
    MAX_LINEAR_SPEED = g_guidance_node->get_parameter("linear_speed_max").as_double();
    MAX_ANGULAR_SPEED = g_guidance_node->get_parameter("angular_speed_max").as_double();
    KD = static_cast<float>(g_guidance_node->get_parameter("KD").as_double());
    drive = g_guidance_node->get_parameter("drive").as_int();
    min_speed = g_guidance_node->get_parameter("min_speed_linear").as_double();
    direct = g_guidance_node->get_parameter("direct").as_int();

    RCLCPP_INFO(g_guidance_node->get_logger(),
        "Linear_speed_max = %.2f, Angular_speed_max= %.2f, goal_radius= %.2f, goal_radius_goal= %.2f. KD = %.2f",
        MAX_LINEAR_SPEED, MAX_ANGULAR_SPEED, GOAL_RADIUS, GOAL_RADIUS_GOAL, KD);

    pub = g_guidance_node->create_publisher<utils::msg::CmdVel>("Cmd_vel", 10);
    sub_amcl = g_guidance_node->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "amcl_pose", 10, CallBackPose);

    int waypoint_mode = g_guidance_node->get_parameter("waypoint_mode").as_int();

    if (waypoint_mode == 0) {
        RCLCPP_WARN(g_guidance_node->get_logger(), "=== WAYPOINT MODE: Reading from LAUNCH FILE PARAMS ===");

        std::string waypoints_x_str = g_guidance_node->get_parameter("waypoints_x").as_string();
        std::string waypoints_y_str = g_guidance_node->get_parameter("waypoints_y").as_string();
        if (!waypoints_x_str.empty() && !waypoints_y_str.empty()) {
            double current_x = x;
            double current_y = y;
            wp.push_back({current_x, current_y});
            RCLCPP_WARN(g_guidance_node->get_logger(),
                "Added STARTING position as wp[0]: (%.3f, %.3f)", current_x, current_y);

            std::vector<double> waypoints_x_temp;
            std::vector<double> waypoints_y_temp;

            std::stringstream ss_x(waypoints_x_str);
            std::stringstream ss_y(waypoints_y_str);
            std::string segment;

            while(std::getline(ss_x, segment, ',')) {
                waypoints_x_temp.push_back(std::stod(segment));
            }

            while(std::getline(ss_y, segment, ',')) {
                waypoints_y_temp.push_back(std::stod(segment));
            }

            if (waypoints_x_temp.size() == waypoints_y_temp.size()) {
                for (size_t i = 0; i < waypoints_x_temp.size(); ++i) {
                    wp.push_back({waypoints_x_temp[i], waypoints_y_temp[i]});
                }
            }

            RCLCPP_WARN(g_guidance_node->get_logger(),
                "Total waypoints loaded: %zu (including starting position)", wp.size());
        } else {
            RCLCPP_WARN(g_guidance_node->get_logger(),
                "waypoint_mode=0 but no waypoints_x/waypoints_y params found!");
        }
    }
    else if (waypoint_mode == 1) {
        RCLCPP_WARN(g_guidance_node->get_logger(), "=== WAYPOINT MODE: Reading from TOPIC (MQTT) ===");

        std::string waypoints_topic = g_guidance_node->get_parameter("waypoints_topic").as_string();
        sub_wp = g_guidance_node->create_subscription<utils::msg::Waypoints>(
            waypoints_topic, rclcpp::QoS(100), CallBackWp);
        RCLCPP_INFO(g_guidance_node->get_logger(), "Subscribed to waypoints topic: %s", waypoints_topic.c_str());
        RCLCPP_INFO(g_guidance_node->get_logger(), "Waiting for waypoints from topic...");
    }
    else {
        RCLCPP_ERROR(g_guidance_node->get_logger(),
            "Invalid waypoint_mode=%d! Use 0 (param) or 1 (topic)", waypoint_mode);
    }

    loopControl = g_guidance_node->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(cycle)),
        []() { ControlVel(); });

    RCLCPP_INFO(g_guidance_node->get_logger(), "=== Guidance node ready ===");
    rclcpp::spin(g_guidance_node);
    rclcpp::shutdown();
    return 0;
}
