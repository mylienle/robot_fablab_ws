#include <mqtt.h>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <sstream>
#include <iomanip>

static volatile int g_should_exit = 0;

rclcpp::Node::SharedPtr g_mqtt_node;
rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_pose;
rclcpp::Subscription<utils::msg::PoseRobot>::SharedPtr sub_yaw;
rclcpp::Subscription<utils::msg::CmdVel>::SharedPtr sub_vel;
rclcpp::TimerBase::SharedPtr loopMqtt;
double theta = 0.0;
double vel_right = 0.0, vel_left = 0.0;
double pos_x = 0.0, pos_y = 0.0;

static std::string mqttScriptsDir()
{
    return ament_index_cpp::get_package_share_directory("mqtt_bridge") + "/scripts";
}

static std::string runMqttScript(const std::string& script_name, const std::string& args)
{
    std::ostringstream cmd;
    cmd << "cd \"" << mqttScriptsDir() << "\" && setsid timeout 2 python3 "
        << script_name << args << " &";
    return cmd.str();
}

void publishMQTTVelocity(double v_left_mps, double v_right_mps)
{
    if (g_should_exit) {
        return;
    }

    std::ostringstream args;
    args.setf(std::ios::fixed);
    args << std::setprecision(6) << " " << v_left_mps << ' ' << v_right_mps;
    std::string cmd = runMqttScript("velocity_publisher.py", args.str());
    std::system(cmd.c_str());
}

void publishMQTTLocation(double x, double y, double theta_val) {
    if (g_should_exit) {
        return;
    }

    std::string command = runMqttScript(
        "location_publisher.py",
        " " + std::to_string(x) + " " + std::to_string(y) + " " + std::to_string(theta_val));

    std::system(command.c_str());
}

void CallBackPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg){
    pos_x = msg->pose.pose.position.x;
    pos_y = msg->pose.pose.position.y;
    double orientation_x = msg->pose.pose.orientation.x;
    double orientation_y = msg->pose.pose.orientation.y;
    double orientation_z = msg->pose.pose.orientation.z;
    double orientation_w = msg->pose.pose.orientation.w;

    tf2::Quaternion q(orientation_x, orientation_y, orientation_z, orientation_w);
    double roll, pitch, amcl_yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, amcl_yaw);
    theta = amcl_yaw * 180 / PI;
}

void CallBackVel_stm (const utils::msg::CmdVel::SharedPtr vel){
    vel_left = vel->v_left_stm;
    vel_right = vel->v_right_stm;
}

void publishMqtt(){
    publishMQTTLocation(pos_x, pos_y, theta);
    publishMQTTVelocity(static_cast<double>(vel_left), static_cast<double>(vel_right));
}

int main(int argc, char **argv){
    rclcpp::init(argc, argv);
    g_mqtt_node = rclcpp::Node::make_shared("Mqtt");

    sub_pose = g_mqtt_node->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "amcl_pose", 10, CallBackPose);
    sub_vel = g_mqtt_node->create_subscription<utils::msg::CmdVel>(
        "Guidance", 10, CallBackVel_stm);
    loopMqtt = g_mqtt_node->create_wall_timer(
        std::chrono::milliseconds(500), []() { publishMqtt(); });

    rclcpp::spin(g_mqtt_node);
    rclcpp::shutdown();
    return 0;
}
