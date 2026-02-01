#include "rclcpp/rclcpp.hpp"
#include <string>
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include <vector>
#include "std_msgs/msg/float64.hpp"
#include <chrono>
#include <signal.h>
class WallFollow : public rclcpp::Node {

public:
    WallFollow() : Node("wall_follow_node")
    {
        // TODO: create ROS subscribers and publishers
    
    drive_publisher = this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(drive_topic, 10);

    scan_subscription = this->create_subscription<sensor_msgs::msg::LaserScan>(
        lidarscan_topic, 10,
        std::bind(&WallFollow::scan_callback, this, std::placeholders::_1));

    prev_time = this->now();

    error_publisher = this->create_publisher<std_msgs::msg::Float64>("/wall_follow_error", 10);

    this->declare_parameter("kp", 2.0);
    this->declare_parameter("kd", 0.15);
    this->declare_parameter("ki", 0.0);
    this->declare_parameter("desired_distance", 1.0);
    this->declare_parameter("max_velocity", 3.0);
    this->declare_parameter("min_velocity", 1.0);
    this->declare_parameter("theta", 45.0);
    
    }

    void emergency_stop()
    {
        auto drive_msg = ackermann_msgs::msg::AckermannDriveStamped();
        drive_msg.drive.speed = 0.0;
        drive_msg.drive.steering_angle = 0.0;
        
        // 로그 찍고 퍼블리시
        RCLCPP_WARN(this->get_logger(), "Emergency Stop");
        drive_publisher->publish(drive_msg);
    }

private:
    // PID CONTROL PARAMS
    double kp = 2.0;
    double kd = 0.15;
    double ki = 0.0;
    double desired_distance = 1.0;
    double max_velocity = 3.0;
    double min_velocity = 1.0;

    double servo_offset = 0.0;
    double prev_error = 0.0;
    double error = 0.0;
    double integral = 0.0;

    double theta = 45.0 * M_PI / 180.0;
    

    rclcpp::Time prev_time;

    // Topics
    std::string lidarscan_topic = "/scan";
    std::string drive_topic = "/drive";
    /// TODO: create ROS subscribers and publishers
    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_publisher;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr error_publisher;

    double get_range(float* range_data, double angle)
    {

        // TODO: implement
        int idx = (angle - (-135.0)) / 0.25;
        double range = range_data[idx];

        return range;
    }

    /*
    double get_error(float* range_data, double dist)
    {

        // TODO:implement
        double L = 1.0;
        double theta = 45.0 * (M_PI / 180.0); // in radians
        double b_angle = 90.0 * (M_PI / 180.0);
        double a_angle = b_angle - (theta);

        double a = get_range(range_data, a_angle * (180.0 / M_PI));
        double b = get_range(range_data, b_angle * (180.0 / M_PI));
        double alpha = atan((a * cos(theta) - b) / (a * sin(theta)));

        double error = dist - (b * cos(alpha)) - (L * sin(alpha));
        return error;
    }
    */

    double get_adaptive_error(float* range_data, double desired_dist)
    {
     
        // 왼쪽 벽
        double a_left = get_range(range_data, 45.0);  // 90 - 45
        double b_left = get_range(range_data, 90.0);
        double alpha_left = atan((a_left * cos(theta) - b_left) / (a_left * sin(theta)));
        double dist_left = b_left * cos(alpha_left);
    
        // 오른쪽 벽
        double a_right = get_range(range_data, -45.0);  // -90 + 45
        double b_right = get_range(range_data, -90.0);
        double alpha_right = atan((a_right * cos(theta) - b_right) / (a_right * sin(theta)));
        double dist_right = b_right * cos(alpha_right);
    
        // 유효한 거리 판단
        bool left_valid = std::isfinite(dist_left) && dist_left < 3.0;
        bool right_valid = std::isfinite(dist_right) && dist_right < 3.0;
    
        // 경우의 수 처리
        if (!left_valid && !right_valid) {
            return 0.0;  // 양쪽 다 없으면 직진
        }
        else if (!left_valid) {
            // 왼쪽만 없으면 오른쪽 기준
            return -1.0 * (desired_dist - dist_right);  // 부호 반전
        }
        else if (!right_valid) {
            // 오른쪽만 없으면 왼쪽 기준
            return desired_dist - dist_left;
        }
        else {
            // 양쪽 다 있으면 가중 평균 (가까운 쪽이 더 중요)
            double w_left = 1.0 / (dist_left + 0.1);
            double w_right = 1.0 / (dist_right + 0.1);
        
            double error_left = desired_dist - dist_left;
            double error_right = -1.0 * (desired_dist - dist_right);
        
            return (w_left * error_left + w_right * error_right) / (w_left + w_right);
        }
    }

    void pid_control(double error, double velocity)
    {
        rclcpp::Time current_time = this->now();
        double dt = (current_time - prev_time).seconds();
        if (dt <= 0.0) {
            dt = 0.01;
        }

        double P = kp * error;
        integral += error * dt;
        double I = integral +  ki * error;
        double D = kd * (error - prev_error) / dt;

        double angle = -(P + I + D);
        // TODO: Use kp, ki & kd to implement a PID controller

        auto error_msg = std_msgs::msg::Float64();
        error_msg.data = error;
        error_publisher->publish(error_msg);

        auto drive_msg = ackermann_msgs::msg::AckermannDriveStamped();
        // TODO: fill in drive message and publish
        drive_msg.drive.steering_angle = angle;
        drive_msg.drive.speed = velocity;
        drive_publisher->publish(drive_msg);

        prev_error = error;
        prev_time = current_time;
    }

    void scan_callback(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg) 
    {
        this->get_parameter("kp", kp);
        this->get_parameter("kd", kd);
        this->get_parameter("ki", ki);
        this->get_parameter("desired_distance", desired_distance);
        this->get_parameter("max_velocity", max_velocity);
        this->get_parameter("min_velocity", min_velocity);
        this->get_parameter("theta", theta);

        // std::vector<float> ranges_vector = scan_msg->ranges;
        float* ranges = const_cast<float*>(&scan_msg->ranges[0]);
        
        // TODO: replace with error calculated by get_error()
        double error = get_adaptive_error(ranges, desired_distance);
        // TODO: calculate desired car velocity based on error
        double velocity = (std::abs(error) > 0.2) ? min_velocity : max_velocity;
        // TODO: actuate the car with PID
        pid_control(error, velocity);
    }

};

std::shared_ptr<WallFollow> node_ptr = nullptr;

void my_sigint_handler(int sig)
{
    // 1. 차부터 멈춘다 (아직 ROS가 살아있을 때)
    if (node_ptr) {
        node_ptr->emergency_stop();
    }

    // 2. 메시지가 날아갈 시간을 조금 준다 (0.1초)
    // 이 시간 동안 ROS Context는 살아있어야 함
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // 3. 이제 ROS를 죽인다
    rclcpp::shutdown();
}

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);

    node_ptr = std::make_shared<WallFollow>();

    signal(SIGINT, my_sigint_handler);

    rclcpp::spin(std::static_pointer_cast<rclcpp::Node>(node_ptr));
    node_ptr = nullptr;
    return 0;
}