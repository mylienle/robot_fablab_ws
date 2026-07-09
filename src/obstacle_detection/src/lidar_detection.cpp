#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <cmath>
#include <algorithm>

class ObstacleDetector : public rclcpp::Node
{
public:
    ObstacleDetector()
    : Node("front_obstacle_detector")
    {
        this->declare_parameter("front_angle_range", 15.0);
        this->declare_parameter("obstacle_threshold", 0.8);

        front_angle_range_ = this->get_parameter("front_angle_range").as_double();
        obstacle_threshold_ = this->get_parameter("obstacle_threshold").as_double();

        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 10,
            std::bind(&ObstacleDetector::scanCallback, this, std::placeholders::_1));
    }

private:
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    double front_angle_range_;
    double obstacle_threshold_;

    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        int total_beams = static_cast<int>(msg->ranges.size());

        double angle_increment = msg->angle_increment;
        double angle_min = msg->angle_min;

        double range_rad = front_angle_range_ * M_PI / 180.0;

        int start_idx = static_cast<int>((0 - range_rad - angle_min) / angle_increment);
        int end_idx   = static_cast<int>((0 + range_rad - angle_min) / angle_increment);

        start_idx = std::max(0, start_idx);
        end_idx   = std::min(total_beams - 1, end_idx);

        bool obstacle_detected = false;
        double min_dist = 10.0;

        for (int i = start_idx; i <= end_idx; i++)
        {
            double d = msg->ranges[i];
            if (std::isnan(d) || std::isinf(d)) continue;

            min_dist = std::min(min_dist, d);

            if (d < obstacle_threshold_)
            {
                obstacle_detected = true;
            }
        }

        if (obstacle_detected)
        {
            RCLCPP_WARN(this->get_logger(), "OBSTACLE AHEAD! Closest distance: %.2f m", min_dist);
        }
        else
        {
            RCLCPP_INFO(this->get_logger(), "Clear ahead. Min dist: %.2f m", min_dist);
        }
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ObstacleDetector>());
    rclcpp::shutdown();
    return 0;
}
