
#include <guidance.h>
#include <ros/package.h>
#include <gazebo_msgs/ModelStates.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <nav_msgs/Odometry.h>
#include <tf/tf.h>
#include <algorithm> 
#include <math.h>
#include <string>
#include <cstdlib>
#include <vector>
#include <sstream>
#include <utility>
#include "guidance.h"
#include "pid.h"

PID pid_controller;

bool is_home = false;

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

double waypoint_turn_severity(size_t waypoint_index,
                              const std::vector<std::pair<double, double>>& waypoints) {
    if (waypoint_index == 0 || waypoint_index + 1 >= waypoints.size()) {
        return 0.0;
    }

    const double incoming_heading =
        get_heading(waypoints[waypoint_index - 1].first,
                    waypoints[waypoint_index - 1].second,
                    waypoints[waypoint_index].first,
                    waypoints[waypoint_index].second);
    const double outgoing_heading =
        get_heading(waypoints[waypoint_index].first,
                    waypoints[waypoint_index].second,
                    waypoints[waypoint_index + 1].first,
                    waypoints[waypoint_index + 1].second);

    // A 90-degree (or sharper) corner is treated as maximum severity.
    return limit(fabs(normalize_angle(outgoing_heading - incoming_heading)) / (PI / 2.0),
                 0.0, 1.0);
}

void control_los(float goal_x, float goal_y, float previous_x, float previous_y) {
    alpha_k = get_heading(previous_x, previous_y, goal_x, goal_y);
    s_k_1 = (goal_x - previous_x) * cos(alpha_k) + (goal_y - previous_y) * sin(alpha_k); 

    cross_track = (-(x - previous_x) * sin(alpha_k) + (y - previous_y) * cos(alpha_k)) * direct;
    long_track = (x - previous_x) * cos(alpha_k) + (y - previous_y) * sin(alpha_k);
    dist_to_goal = fabs(s_k_1 - long_track);

    const double turn_severity = waypoint_turn_severity(static_cast<size_t>(cnt + 1), wp);
    const double corner_proximity =
        1.0 - limit(dist_to_goal / std::max(CORNER_SLOWDOWN_DISTANCE, 0.01), 0.0, 1.0);
    const double nominal_lookahead =
        (delta_max - delta_min) * exp(-lookahead_cross_track_gain * fabs(cross_track)) + delta_min;
    delta = std::max(delta_min,
                     nominal_lookahead *
                     (1.0 - lookahead_corner_reduction * turn_severity * corner_proximity));

    const double target_heading_raw = normalize_angle(alpha_k + atan2(-cross_track, delta));
    if (!target_heading_initialized) {
        previous_target_heading = target_heading_raw;
        target_heading_initialized = true;
    }
    target_heading = normalize_angle(
        previous_target_heading +
        target_heading_filter_alpha *
        normalize_angle(target_heading_raw - previous_target_heading));
    previous_target_heading = target_heading;

    heading_error = normalize_angle(target_heading - theta);

    // ROS_INFO("CrossTrack = %.2f, LongTrack = %.2f, HeadingDesire = %.2f, HeadingErr = %.2f, Theta = %.2f",cross_track, long_track,target_heading,heading_error,theta);

    filtered_angular_z = pid_controller.pid(heading_error, KD, ANGULAR_SPEED);
        // filtered_angular_z = limit(filtered_angular_z, -MAX_ANGULAR_SPEED, ANGULAR_SPEED);
    // std::cout << "filtered_angular_z = " << filtered_angular_z << "\n";
    filtered_angular_z = limit(filtered_angular_z, -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED);

    perc_dist = (fabs(s_k_1) > 1e-6) ? limit(dist_to_goal / fabs(s_k_1), 0.0, 1.0) : 0.0;

    // Chỉ dừng lại xoay tại chỗ ở waypoint đầu tiên (bắt đầu hành trình)
    if (cnt == 0) {
        if (fabs(heading_error) > 0.5) {
            // Nếu lệch lớn, dừng hẳn, chỉ quay tại chỗ
            linear_x = 0.0;
        } else if (fabs(heading_error) > 0.1) {
            // Nếu lệch vừa, giảm vận tốc tuyến tính theo hàm mũ
            linear_x = limit(MAX_LINEAR_SPEED * exp(-3 * fabs(heading_error)), min_speed, MAX_LINEAR_SPEED);
        } else {
            // Nếu lệch nhỏ, đi nhanh về đích
            linear_x = limit(LINEAR_SPEED * perc_dist, min_speed, MAX_LINEAR_SPEED);
        }
    } else {
        // Các waypoint sau: luôn vừa tiến vừa quay, không dừng lại xoay nữa
        if (fabs(heading_error) > 0.5) {
            linear_x = limit(MAX_LINEAR_SPEED * exp(-3 * fabs(heading_error)), min_speed, MAX_LINEAR_SPEED);
        } else {
            linear_x = limit(LINEAR_SPEED * perc_dist, min_speed, MAX_LINEAR_SPEED);
        }
    }
    filtered_angular_z = low_pass_filter(angular_z, filtered_angular_z, angular_filter_alpha);
    // filtered_angular_z = low_pass_filter(filtered_angular_z, angular_z);
    angular_z = filtered_angular_z;

    if (turn_severity > 0.0 && corner_proximity > 0.0) {
        const double corner_speed_limit =
            MAX_LINEAR_SPEED -
            (MAX_LINEAR_SPEED - MIN_CORNER_SPEED) * turn_severity * corner_proximity;
        linear_x = std::min(linear_x, std::max(MIN_CORNER_SPEED, corner_speed_limit));
    }

    // === RÀNG BUỘC VẬN TỐC TUYẾN TÍNH THEO ĐỘ CONG QUỸ ĐẠO ===
    // L là khoảng cách giữa 2 bánh xe, ở đây lấy L = 0.57 (giống hệ số trong công thức tính v_left/v_right)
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
        ROS_INFO_THROTTLE(1.0, "[LOS] linear_x=%.4f, angular_z=%.4f, kappa=%.4f, v_limit=%.4f",
                          linear_x, angular_z, kappa, v_limit);
    }
    linear_x = v;
}

double calc_adaptive_radius(size_t waypoint_index,
                            const std::vector<std::pair<double, double>>& waypoints,
                            double base_radius,
                            double minimum_radius) {
    const double turn_severity = waypoint_turn_severity(waypoint_index, waypoints);
    const double radius = base_radius - (base_radius - minimum_radius) * turn_severity;
    return limit(radius, minimum_radius, base_radius);
}

void tranfer_wp() {
    ROS_INFO_THROTTLE(2, "=== tranfer_wp DEBUG === wp.size=%zu, cnt=%d, robot=(%.2f, %.2f)", wp.size(), cnt, x, y);

    if (wp.size() == 0) {
        ROS_WARN_THROTTLE(5, "No waypoints received yet!");
        linear_x = 0.0;
        angular_z = 0.0;
        return;
    }

    if (wp.size() == 1) {
        ROS_WARN_THROTTLE(5, "Only 1 waypoint! Need at least 2 for navigation. Current wp[0]=(%.2f, %.2f)", 
                         wp[0].first, wp[0].second);
        linear_x = 0.0;
        angular_z = 0.0;
        return;
    }

    if (cnt + 1 >= (wp.size())) {
        // ROS_INFO_THROTTLE(2, "Reached final waypoint #%d - Stopping Robot", cnt);
        linear_x = 0.0;
        angular_z = 0.0;
        is_home = true;
        return;
    }
    else {
        // ROS_INFO_THROTTLE(2, "Moving to waypoint #%d: (%.2f, %.2f) from wp[%d]=(%.2f, %.2f)", 
        //                  cnt+1, wp[cnt+1].first, wp[cnt+1].second, 
        //                  cnt, wp[cnt].first, wp[cnt].second);
        control_los(wp[cnt+1].first, wp[cnt+1].second, wp[cnt].first, wp[cnt].second);
    }

    const bool approaching_final_goal =
        wp.size() >= 2 && (static_cast<size_t>(cnt + 1) == wp.size() - 1);
    const double adaptive_radius =
        calc_adaptive_radius(static_cast<size_t>(cnt + 1), wp,
                             GOAL_RADIUS, MIN_WAYPOINT_RADIUS);
    const double goal_radius_eff =
        approaching_final_goal ? GOAL_RADIUS_GOAL : adaptive_radius;
    const double distance_to_waypoint =
        hypot(wp[cnt + 1].first - x, wp[cnt + 1].second - y);

    // Chỉ tăng cnt khi đã chỉnh hướng đủ nhỏ ở waypoint đầu tiên
    if (distance_to_waypoint <= goal_radius_eff &&
        (cnt != 0 || fabs(heading_error) < 0.2)) {
        // ROS_INFO("Reached waypoint #%d: (%.2f, %.2f) ✓✓✓", cnt+1, wp[cnt+1].first, wp[cnt+1].second);
        cnt +=1;
        target_heading_initialized = false;

        // Neu da den waypoint cuoi cung
        if (cnt + 1 >= wp.size()) {
            // Chi publish MQTT 1 lan duy nhat
            if (!has_published_arrival) {
                ROS_WARN("========================================");
                ROS_WARN("✓✓✓ REACHED FINAL DESTINATION ✓✓✓");
                ROS_WARN("Publishing arrival status to MQTT...");
                ROS_WARN("========================================");

                std::string script_dir = ros::package::getPath("mqtt_bridge") + "/scripts";
                std::string script_path = "cd \"" + script_dir + "\" && python2 publish_arrival.py";
                int result = system(script_path.c_str());

                if (result == 0) {
                    ROS_WARN("Successfully published arrival status to MQTT");
                } else {
                    ROS_ERROR("Failed to publish arrival status (exit code: %d)", result);
                }

                // Danh dau da publish de khong spam
                has_published_arrival = true;

                ROS_WARN("========================================");
                ROS_WARN("🔄 Robot stopped - Ready for new waypoints!");
                ROS_WARN("Current position: (%.3f, %.3f)", x, y);
                ROS_WARN("========================================");
            }

            // Dung robot
            linear_x = 0.0;
            angular_z = 0.0;
        }
    }
}

void CallBackPose(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg){
    x = msg->pose.pose.position.x;
    y = msg->pose.pose.position.y;
    double orientation_x = msg->pose.pose.orientation.x;
    double orientation_y = msg->pose.pose.orientation.y;
    double orientation_z = msg->pose.pose.orientation.z;
    double orientation_w = msg->pose.pose.orientation.w;

    tf::Quaternion q(orientation_x, orientation_y, orientation_z, orientation_w);
    double roll, pitch, amcl_yaw;
    tf::Matrix3x3(q).getRPY(roll, pitch, amcl_yaw);
    theta = amcl_yaw;
}

void CallBackWp(const utils::waypoints::ConstPtr& msg) {
    // Kiem tra neu da hoan thanh mission truoc do (da den waypoint cuoi) 
    // thi reset tat ca de bat dau mission moi
    if (has_published_arrival && wp.size() > 0) {
        ROS_WARN("========================================");
        ROS_WARN("🆕 NEW MISSION DETECTED - Resetting all waypoints!");
        ROS_WARN("========================================");
        wp.clear();
        cnt = 0;
        has_published_arrival = false;
        linear_x = 0.0;
        angular_z = 0.0;
        target_heading_initialized = false;
    }
    
    // Neu day la waypoint dau tien cua mission moi, them vi tri hien tai lam diem xuat phat
    if (wp.size() == 0) {
        double current_x = x;
        double current_y = y;
        wp.push_back({current_x, current_y});
        ROS_WARN("✓✓✓ Added STARTING position as wp[0]: (%.3f, %.3f) ✓✓✓", current_x, current_y);
        
        // Reset flag khi bat dau mission moi
        has_published_arrival = false;
        is_home = false;
        target_heading_initialized = false;
    }
    
    wp.push_back({msg->direction_x, msg->direction_y});
    ROS_INFO("✓ Received waypoint #%zu: (%.3f, %.3f)", wp.size()-1, msg->direction_x, msg->direction_y);
    
    // In ra tat ca cac waypoint hien tai
    ROS_INFO("    Total waypoints: %zu", wp.size());
    for (size_t i = 0; i < wp.size(); i++) {
        if (i == 0) {
            ROS_INFO("      wp[%zu] = (%.3f, %.3f) <- STARTING POSITION", i, wp[i].first, wp[i].second);
        } else {
            ROS_INFO("      wp[%zu] = (%.3f, %.3f) <- GOAL", i, wp[i].first, wp[i].second);
        }
    }
}

void ControlVel(const ros::TimerEvent& event){
    utils::cmd_vel cmd;
    tranfer_wp();

    const double L = 0.57;
    cmd.v_left = -(linear_x - (angular_z * L / 2)) * drive;
    cmd.v_right = (linear_x + (angular_z * L / 2)) * drive;


    // cmd.v_left = -(linear_x - (angular_z * 0.57/ 2)) * drive;
    // cmd.v_right = (linear_x + (angular_z * 0.57/ 2)) * drive;
   
    // ROS_INFO("v_left = %.2f, v_right = %.2f, ANGULAR = %.2f", cmd.v_left, cmd.v_right, angular_z);
    if (!is_home){
        pub.publish(cmd);
    }
}


int main(int argc, char **argv){
    ros::init(argc,argv,"Guidance_node");
    
    ros::NodeHandle arg_nh("~");
    arg_nh.getParam("linear_speed", LINEAR_SPEED);
    arg_nh.getParam("angular_speed", ANGULAR_SPEED);
    arg_nh.getParam("goal_radius", GOAL_RADIUS);
    if (!arg_nh.getParam("goal_radius_goal", GOAL_RADIUS_GOAL))
        GOAL_RADIUS_GOAL = GOAL_RADIUS;
    arg_nh.getParam("cycle", cycle);
    arg_nh.getParam("linear_speed_max", MAX_LINEAR_SPEED);
    arg_nh.getParam("angular_speed_max", MAX_ANGULAR_SPEED);
    arg_nh.getParam("KD", KD);
    arg_nh.getParam("drive", drive);
    arg_nh.getParam("min_speed_linear", min_speed);
    arg_nh.getParam("direct", direct);
    arg_nh.param("min_waypoint_radius", MIN_WAYPOINT_RADIUS, 0.25);
    arg_nh.param("lookahead_min", delta_min, 0.35);
    arg_nh.param("lookahead_max", delta_max, 0.75);
    arg_nh.param("lookahead_cross_track_gain", lookahead_cross_track_gain, 0.9);
    arg_nh.param("lookahead_corner_reduction", lookahead_corner_reduction, 0.45);
    arg_nh.param("target_heading_filter_alpha", target_heading_filter_alpha, 0.85);
    arg_nh.param("angular_filter_alpha", angular_filter_alpha, 0.45);
    arg_nh.param("corner_slowdown_distance", CORNER_SLOWDOWN_DISTANCE, 1.5);
    arg_nh.param("min_corner_speed", MIN_CORNER_SPEED, 0.2);

    MIN_WAYPOINT_RADIUS = limit(MIN_WAYPOINT_RADIUS, 0.05, GOAL_RADIUS);
    delta_min = std::max(delta_min, 0.05);
    delta_max = std::max(delta_max, delta_min);
    lookahead_corner_reduction = limit(lookahead_corner_reduction, 0.0, 0.9);
    target_heading_filter_alpha = limit(target_heading_filter_alpha, 0.0, 1.0);
    angular_filter_alpha = limit(angular_filter_alpha, 0.0, 1.0);
    CORNER_SLOWDOWN_DISTANCE = std::max(CORNER_SLOWDOWN_DISTANCE, 0.1);
    MIN_CORNER_SPEED = limit(MIN_CORNER_SPEED, 0.0, MAX_LINEAR_SPEED);

    ROS_INFO("Linear_speed_max=%.2f, Angular_speed_max=%.2f, goal_radius=%.2f, goal_radius_goal=%.2f, KD=%.2f",
             MAX_LINEAR_SPEED, MAX_ANGULAR_SPEED, GOAL_RADIUS, GOAL_RADIUS_GOAL, KD);
    ROS_INFO("Corner tuning: radius_min=%.2f, lookahead=[%.2f, %.2f], corner_speed_min=%.2f",
             MIN_WAYPOINT_RADIUS, delta_min, delta_max, MIN_CORNER_SPEED);
    ros::NodeHandle nh;

    pub = nh.advertise<utils::cmd_vel>("Cmd_vel", 10);
    // sub_scan = nh.subscribe("scan", 10, CallBackScan);
    sub_amcl = nh.subscribe("amcl_pose", 10, CallBackPose); 

    // ========================================================================
    // CHON CHE DO DOC WAYPOINTS
    // ========================================================================
    // waypoint_mode = 0: Doc tu PARAM (cach cu)
    // waypoint_mode = 1: Doc tu TOPIC (cach moi - MQTT)
    int waypoint_mode = 1; // Mac dinh dung topic
    arg_nh.getParam("waypoint_mode", waypoint_mode);

    if (waypoint_mode == 0) {
        // ========================================================================
        // TRUONG HOP 1: Doc waypoints tu LAUNCH FILE PARAMS - Cach cu
        // ========================================================================
        ROS_WARN("=== WAYPOINT MODE: Reading from LAUNCH FILE PARAMS ===");
        
        std::string waypoints_x_str, waypoints_y_str;
        if (arg_nh.getParam("waypoints_x", waypoints_x_str) && arg_nh.getParam("waypoints_y", waypoints_y_str)) {
            
            // THEM DIEM XUAT PHAT (vi tri hien tai cua robot) - GIONG NHU FILE CU
            double current_x = x;
            double current_y = y;
            wp.push_back({current_x, current_y});
            ROS_WARN("✓ Added STARTING position as wp[0]: (%.3f, %.3f)", current_x, current_y);
            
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
                    // ROS_INFO("Loaded waypoint #%zu from param: (%.3f, %.3f)", wp.size()-1, waypoints_x_temp[i], waypoints_y_temp[i]);
                }
            }
            
            ROS_WARN("Total waypoints loaded: %zu (including starting position)", wp.size());
        } else {
            ROS_WARN("waypoint_mode=0 but no waypoints_x/waypoints_y params found!");
        }
    } 
    else if (waypoint_mode == 1) {
        // ========================================================================
        // TRUONG HOP 2: Doc waypoints tu TOPIC (MQTT) - Cach moi
        // ========================================================================
        ROS_WARN("=== WAYPOINT MODE: Reading from TOPIC (MQTT) ===");
        
        std::string waypoints_topic = "waypoints";
        arg_nh.getParam("waypoints_topic", waypoints_topic);
        sub_wp = nh.subscribe(waypoints_topic, 100, CallBackWp);
        ROS_INFO("Subscribed to waypoints topic: %s", waypoints_topic.c_str());
        ROS_INFO("Waiting for waypoints from topic...");
    }
    else {
        ROS_ERROR("Invalid waypoint_mode=%d! Use 0 (param) or 1 (topic)", waypoint_mode);
    }
    
    // ========================================================================
    // Start control loop
    // ========================================================================
    loopControl = nh.createTimer(ros::Duration(cycle), ControlVel);
    
    ROS_INFO("=== Guidance node ready ===");
    ros::spin();
    return 0;

}