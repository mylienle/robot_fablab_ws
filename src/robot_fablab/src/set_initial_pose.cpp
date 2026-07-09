#include <rclcpp/rclcpp.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <string>
#include <thread>
#include <chrono>

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("set_initial_pose_cpp");

    auto pub = node->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose", rclcpp::QoS(1).transient_local());

    RCLCPP_WARN(node->get_logger(), "Waiting 3 seconds for AMCL to be ready...");
    std::this_thread::sleep_for(std::chrono::seconds(3));

    std::string yaml_file = ament_index_cpp::get_package_share_directory("robot_fablab")
        + "/config/initial_pose.yaml";
    YAML::Node config;
    try {
        config = YAML::LoadFile(yaml_file);
    } catch (const std::exception &e) {
        RCLCPP_ERROR(node->get_logger(), "Failed to load YAML: %s", e.what());
        return 1;
    }

    geometry_msgs::msg::PoseWithCovarianceStamped pose_msg;

    pose_msg.header.frame_id = config["header"]["frame_id"].as<std::string>();
    pose_msg.header.stamp = node->get_clock()->now();

    pose_msg.pose.pose.position.x = config["pose"]["pose"]["position"]["x"].as<double>();
    pose_msg.pose.pose.position.y = config["pose"]["pose"]["position"]["y"].as<double>();
    pose_msg.pose.pose.position.z = config["pose"]["pose"]["position"]["z"].as<double>();

    pose_msg.pose.pose.orientation.x = config["pose"]["pose"]["orientation"]["x"].as<double>();
    pose_msg.pose.pose.orientation.y = config["pose"]["pose"]["orientation"]["y"].as<double>();
    pose_msg.pose.pose.orientation.z = config["pose"]["pose"]["orientation"]["z"].as<double>();
    pose_msg.pose.pose.orientation.w = config["pose"]["pose"]["orientation"]["w"].as<double>();

    const YAML::Node& cov = config["pose"]["covariance"];
    for (size_t i = 0; i < 36; ++i)
        pose_msg.pose.covariance[i] = cov[i].as<double>();

    pub->publish(pose_msg);
    RCLCPP_INFO(node->get_logger(), "Published initial pose from YAML");

    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::seconds(1));
    rclcpp::shutdown();
    return 0;
}
