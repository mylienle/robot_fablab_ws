#include "pid.h"

double PID::pid(double error, float kd, float kp, const rclcpp::Clock::SharedPtr & clock) {
    current_time = clock->now().seconds();
    dt = (last_time > 0) ? (current_time - last_time) : 0.01;

    if (dt < 0.001) dt = 0.001;
    derivate = (error - last_value) / dt;
    double alpha_d = 0.2;
    filter_derivate = alpha_d * derivate + (1 - alpha_d) * filter_derivate;
    last_value = error;
    last_time = current_time;
    return kp * error + kd * derivate;
}
