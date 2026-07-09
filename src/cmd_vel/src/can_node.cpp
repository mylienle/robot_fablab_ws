#include <cmath>
#include "can_node.h"
#include "wheel_odometry.hpp"
#include <cstdlib>
#include <string>
#include <sstream>
#include <map>
#include <vector>
#include <chrono>
#include <ctime>
#include <iomanip>
#include <fstream>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

#define PI 3.14159265358979323846

float yaw_angle = 0;
int right_wheel_velocity = 0;
int left_wheel_velocity = 0;
float x = 0;
float y = 0;
float wheel_yaw = 0;
float yaw = 0;
float theta_yaw = 0;
std::mutex wheel_odom_mutex;
float yaw_offset = 0;
float yaw_prev = 0.0;
bool initialized = false;
int odom_count = 0;
float qx_prev, qy_prev, qz_prev, qw_prev;

static volatile int g_should_exit = 0;

rclcpp::Node::SharedPtr g_node;
rclcpp::Publisher<utils::msg::PoseRobot>::SharedPtr pub;
rclcpp::Publisher<utils::msg::CmdVel>::SharedPtr pub_vel_stm;
rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;
rclcpp::Subscription<utils::msg::CmdVel>::SharedPtr sub;
rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amcl_sub;
rclcpp::TimerBase::SharedPtr loopControl;
rclcpp::TimerBase::SharedPtr loopControl2;
rclcpp::TimerBase::SharedPtr cnt_byte;
int number, new_number, calib;
float cycle_transmit = 0;
int cnt_receive_odom = 0;
int cnt_receive_imu = 0;
int cnt_send = 0;
float right_mps = 0.0;
float left_mps = 0.0;
float qx = 0.0;
float qy = 0.0;
float qz = 0.0;
float qw = 0.0;
double roll, pitch, quaternion_yaw;
float gyro_z = 0.0;
float v_left = 0.0;
float v_right = 0.0;

WaveshareCAN can("/dev/usbcan", 2000000, 2.0);

static const std::map<std::vector<uint8_t>, std::pair<std::string, std::string>> rfid_database = {
    {{0xd2, 0x0f, 0x49, 0x2e, 0xba, 0x55, 0xaa, 0xc8}, {"HOAI PHU", "Phu"}},
    {{0xd2, 0xb1, 0x3d, 0x05, 0x5b, 0x55, 0xaa, 0xc8}, {"MINH KY", "Ky"}},
    {{0xfa, 0xdc, 0x02, 0xcd, 0xe9, 0x55, 0xaa, 0xc8}, {"QUANG DUY", "Duy"}},
    {{0xef, 0xa8, 0x98, 0x1e, 0xc1, 0x55, 0xaa, 0xc8}, {"CHI THIEN", "Thien"}},
    {{0xb6, 0x87, 0x13, 0x2b, 0x09, 0x55, 0xaa, 0xc8}, {"VAN LOI", "Loi"}},
    {{0xc2, 0xbf, 0xb0, 0x2e, 0xe3, 0x55, 0xaa, 0xc8}, {"BACH THU", "Thu"}},
    {{0xd2, 0xb8, 0x3d, 0x04, 0x5b, 0x55, 0xaa, 0xc8}, {"DINH HUY", "Huy"}}};

static std::string mqttScriptsDir()
{
    return ament_index_cpp::get_package_share_directory("mqtt_bridge") + "/scripts";
}

void publishMQTTMessage(const std::string &user_name, const std::string &mqtt_msg, const std::string &timestamp)
{
    if (g_should_exit) {
        return;
    }

    const std::string script_dir = mqttScriptsDir();
    std::string command = "cd \"" + script_dir + "\" && setsid timeout 2 python3 name_publisher.py \""
        + mqtt_msg + "\" \"" + user_name + "\" \"" + timestamp + "\" &";
    system(command.c_str());
}

int ConvertPulse(float &velocity)
{
    const float wheel_radius = 100;
    const int pulse_per_revolution = 10000;
    int pulse = static_cast<int>(pulse_per_revolution * velocity * 1000 / (2 * PI * wheel_radius));
    return pulse;
}

float ConvertVelocityFromPulse(int pulse)
{
    const float wheel_radius = 100.0f;
    const int pulse_per_revolution = 10000;
    const float circumference_mm = 2.0f * PI * wheel_radius;

    float velocity_mps = (static_cast<float>(pulse) * circumference_mm) /
                         (static_cast<float>(pulse_per_revolution) * 1000);
    return velocity_mps;
}

void send_vel(WaveshareCAN &can_device)
{
    try
    {
        int right_vel = right_wheel_velocity;
        int left_vel = left_wheel_velocity;

        uint8_t data[8];
        std::memcpy(data, &left_vel, sizeof(int));
        std::memcpy(data + 4, &right_vel, sizeof(int));

        std::vector<uint8_t> velocity_data(data, data + 8);
        can_device.send(0x030, velocity_data);
    }
    catch (const std::exception &e)
    {
        std::cerr << "Invalid velocity input: " << e.what() << std::endl;
    }
}

void CallBackVel(const utils::msg::CmdVel::SharedPtr cmd_vel)
{
    v_left = cmd_vel->v_left;
    v_right = cmd_vel->v_right;

    v_left *= 20;
    v_right *= 20;

    left_wheel_velocity = ConvertPulse(v_left);
    right_wheel_velocity = ConvertPulse(v_right);

    if (number == 2) {
        send_vel(can);
    }
}

void CallBackAmclPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
    double orientation_x = msg->pose.pose.orientation.x;
    double orientation_y = msg->pose.pose.orientation.y;
    double orientation_z = msg->pose.pose.orientation.z;
    double orientation_w = msg->pose.pose.orientation.w;

    tf2::Quaternion q(orientation_x, orientation_y, orientation_z, orientation_w);
    double roll_amcl, pitch_amcl, amcl_yaw;
    tf2::Matrix3x3(q).getRPY(roll_amcl, pitch_amcl, amcl_yaw);

    theta_yaw = static_cast<float>(amcl_yaw * 180 / PI);
}

int16_t hex_to_signed(const std::vector<uint8_t> &data, size_t start_idx, size_t bits = 16)
{
    (void)bits;
    uint16_t value = (data[start_idx] << 8) | data[start_idx + 1];
    return static_cast<int16_t>(value);
}

uint16_t hex_to_unsigned(const std::vector<uint8_t> &data, size_t start_idx)
{
    return static_cast<uint16_t>((data[start_idx] << 8) | data[start_idx + 1]);
}

void publish_yaw(float yaw_angle_val)
{
    utils::msg::PoseRobot pose;
    pose.yaw = yaw_angle_val;
    pub->publish(pose);
}

float mapf(float x_val, float in_min, float in_max, float out_min, float out_max)
{
    return (x_val - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

void process_frame(uint16_t can_id, const std::vector<uint8_t> &data,
                   rclcpp::Time & lasttime)
{
    switch (can_id)
    {
    case 0x19:
    {
        std::cout << "ID 0x" << std::hex << can_id << std::dec << " receive RFID hex: ";
        for (uint8_t b : data)
        {
            std::cout << std::hex << std::setw(2) << std::setfill('0') << (int)b << " ";
        }
        std::cout << std::dec << std::endl;

        auto it = rfid_database.find(data);
        if (it != rfid_database.end())
        {
            const std::string &full_name = it->second.first;
            const std::string &short_name = it->second.second;

            auto now = std::chrono::system_clock::now();
            std::time_t now_time = std::chrono::system_clock::to_time_t(now);

            std::stringstream ss;
            ss << std::put_time(std::localtime(&now_time), "%H:%M:%S");
            std::string timestamp = ss.str();

            std::cout << "RFID detected: " << full_name << std::endl;
            publishMQTTMessage(full_name, short_name, timestamp);
        }
        else
        {
            std::cout << "Unknown RFID data" << std::endl;
        }
        break;
    }
    case 0x12:
        break;
    case 0x15:
    {
        if (data.size() < 8)
        {
            std::cerr << "Error: Insufficient data bytes for ID 0x015\n";
            return;
        }
        qw = hex_to_signed(data, 0) / 10000.0;
        qx = hex_to_signed(data, 2) / 10000.0;
        qy = hex_to_signed(data, 4) / 10000.0;
        qz = hex_to_signed(data, 6) / 10000.0;

        tf2::Quaternion q(qx, qy, qz, qw);
        tf2::Matrix3x3(q).getRPY(roll, pitch, quaternion_yaw);
        cnt_receive_imu++;
        break;
    }
    case 0x13:
    {
        if (data.size() < 6) {
            RCLCPP_WARN(g_node->get_logger(), "IMU Gyro CAN frame invalid size!");
            break;
        }

        int16_t gx_raw = (int16_t)((data[0] << 8) | data[1]);
        int16_t gy_raw = (int16_t)((data[2] << 8) | data[3]);
        int16_t gz_raw = (int16_t)((data[4] << 8) | data[5]);

        float gx_deg = gx_raw / 16.0f;
        float gy_deg = (float)gy_raw / 16.0f;
        float gz_deg = (float)gz_raw / 16.0f;

        float gx_rad = gx_deg * PI / 180.0f;
        float gy_rad = gy_deg * PI / 180.0f;
        float gz_rad = gz_deg * PI / 180.0f;

        (void)gx_rad;
        (void)gy_rad;
        gyro_z = gz_rad;
        cnt_receive_imu++;
        break;
    }
    case 0x11:
    {
        if (data.size() != 8)
        {
            std::cerr << "Error: Expected 8 bytes for ID 0x011, but received " << data.size() << " bytes.\n";
            return;
        }

        int received_left_vel;
        std::memcpy(&received_left_vel, &data[0], sizeof(int));

        int received_right_vel;
        std::memcpy(&received_right_vel, &data[4], sizeof(int));

        left_mps = ConvertVelocityFromPulse(received_left_vel);
        right_mps = ConvertVelocityFromPulse(received_right_vel);
        updateWheelOdometry(left_mps, right_mps, odom_pub, lasttime, g_node->get_clock());
        cnt_receive_odom++;
        break;
    }
    default:
        break;
    }
}

std::string generateCSVFileName()
{
    auto now = std::chrono::system_clock::now();
    std::time_t now_time = std::chrono::system_clock::to_time_t(now);

    std::stringstream filename;
    filename << "/tmp/can_data_";
    filename << std::put_time(std::localtime(&now_time), "%Y%m%d_%H%M%S");
    filename << ".csv";

    return filename.str();
}

void saveDataToCSV(int imu_packages, int odom_packages, int send_packages)
{
    auto now = std::chrono::system_clock::now();
    std::time_t now_time = std::chrono::system_clock::to_time_t(now);
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()) % 1000;

    std::stringstream timestamp;
    timestamp << std::put_time(std::localtime(&now_time), "%Y-%m-%d %H:%M:%S");
    timestamp << "." << std::setfill('0') << std::setw(3) << ms.count();

    static std::string csv_file_path = generateCSVFileName();
    static bool is_first_write = true;

    if (is_first_write) {
        RCLCPP_INFO(g_node->get_logger(), "CSV file created: %s", csv_file_path.c_str());
        is_first_write = false;
    }

    bool file_exists = std::ifstream(csv_file_path).good();

    std::ofstream csv_file(csv_file_path, std::ios::app);
    if (csv_file.is_open()) {
        if (!file_exists) {
            csv_file << "Timestamp,IMU_Packages_per_sec,Odom_Packages_per_sec,Send_Packages_per_sec,"
                     << "Yaw_Angle,Left_Velocity_mps,Right_Velocity_mps,"
                     << "x,y,quaternion_yaw,Left_Velocity_LOS,Right_Velocity_LOS,theta_yaw\n";
        }

        csv_file << timestamp.str() << ","
                 << imu_packages << ","
                 << odom_packages << ","
                 << send_packages << ","
                 << std::fixed << std::setprecision(2) << yaw_angle << ","
                 << std::setprecision(4) << left_mps / 20 << ","
                 << std::setprecision(4) << right_mps / 20 << ","
                 << std::setprecision(4) << x << ","
                 << std::setprecision(4) << y << ","
                 << std::setprecision(4) << quaternion_yaw << ","
                 << std::setprecision(4) << v_left / 20 << ","
                 << std::setprecision(4) << v_right / 20 << ","
                 << std::setprecision(4) << theta_yaw << "\n";
        csv_file.close();
    } else {
        RCLCPP_ERROR(g_node->get_logger(), "Cannot open CSV file: %s", csv_file_path.c_str());
    }
}

void CntBytes()
{
    saveDataToCSV(cnt_receive_imu, cnt_receive_odom, cnt_send);

    if (!g_should_exit) {
        const std::string script_dir = mqttScriptsDir();
        std::stringstream command;
        command << "cd \"" << script_dir << "\" && nohup python3 telemetry_publisher.py "
                << cnt_receive_imu << " "
                << cnt_receive_odom << " "
                << cnt_send << " >/dev/null 2>&1 &";

        system(command.str().c_str());
    }

    cnt_receive_imu = 0;
    cnt_receive_odom = 0;
    cnt_send = 0;
}

void TransmitSTM(rclcpp::Time & lasttime)
{
    (void)lasttime;
    publish_yaw(yaw_angle);

    utils::msg::CmdVel vel;
    vel.v_left_stm = left_mps;
    vel.v_right_stm = right_mps;
    pub_vel_stm->publish(vel);
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    g_node = rclcpp::Node::make_shared("Can_node");

    g_node->declare_parameter("mode", 1);
    g_node->declare_parameter("calib", 0);
    g_node->declare_parameter("cycle_transmit", 0.05);

    number = g_node->get_parameter("mode").as_int();
    calib = g_node->get_parameter("calib").as_int();
    cycle_transmit = static_cast<float>(g_node->get_parameter("cycle_transmit").as_double());

    odom_pub = g_node->create_publisher<nav_msgs::msg::Odometry>("wheel_odometry", 10);
    rclcpp::Time lasttime = g_node->get_clock()->now();
    pub = g_node->create_publisher<utils::msg::PoseRobot>("pose_robot", 10);
    pub_vel_stm = g_node->create_publisher<utils::msg::CmdVel>("Guidance", 10);
    amcl_sub = g_node->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "amcl_pose", 10, CallBackAmclPose);

    can.open();
    can.start_receive_loop([&](uint16_t can_id, const std::vector<uint8_t>& data) {
        process_frame(can_id, data, lasttime);
    });

    RCLCPP_INFO(g_node->get_logger(), "mode = %d", number);

    uint8_t data[8];
    std::memcpy(data, &number, sizeof(int));
    std::vector<uint8_t> velocity_data(data, data + 8);
    can.send(0x020, velocity_data);
    if (number == 1) {
        can.send(0x020, {1, 0, 0, 0, 0, 0, 0, 0});
        std::cout << "send 1" << "\n";
    }
    else if (number == 2) {
        can.send(0x020, {2, 0, 0, 0, 0, 0, 0, 0});
        std::cout << "send 2" << "\n";
    }

    sub = g_node->create_subscription<utils::msg::CmdVel>("Cmd_vel", 10, CallBackVel);
    cnt_byte = g_node->create_wall_timer(
        std::chrono::milliseconds(100), []() { CntBytes(); });

    loopControl = g_node->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(cycle_transmit)),
        [&]() {
            can.send(0x050, {1, 0, 0, 0, 0, 0, 0, 0});
            cnt_send++;
            TransmitSTM(lasttime);
        });

  loopControl2 = g_node->create_wall_timer(
        std::chrono::milliseconds(100), []() {});

    new_number = number;

    std::thread param_monitor([&]() {
        rclcpp::Rate rate(5.0);
        while (rclcpp::ok()) {
            g_node->get_parameter("mode", new_number);
            if (new_number != number) {
                number = new_number;
                RCLCPP_WARN(g_node->get_logger(), "Mode changed at runtime to: %d", number);
                uint8_t data2[8];
                std::memcpy(data2, &number, sizeof(int));
                std::vector<uint8_t> velocity_data2(data2, data2 + 8);
                can.send(0x020, velocity_data2);
            }
            rate.sleep();
        }
    });

    rclcpp::spin(g_node);
    param_monitor.join();
    rclcpp::shutdown();
    return 0;
}
