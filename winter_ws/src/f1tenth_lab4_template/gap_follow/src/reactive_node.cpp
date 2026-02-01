#include "rclcpp/rclcpp.hpp"
#include <string>
#include <vector>
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include <vector>
#include <chrono>
#include <signal.h>


/// CHECK: include needed ROS msg type headers and libraries

class ReactiveFollowGap : public rclcpp::Node {
// Implement Reactive Follow Gap on the car
// This is just a template, you are free to implement your own node!

public:
    ReactiveFollowGap() : Node("reactive_node")
    {
        /// TODO: create ROS subscribers and publishers
        // 1. Subscriber: LiDAR 데이터 받음
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        lidarscan_topic, 10, std::bind(&ReactiveFollowGap::lidar_callback, this, std::placeholders::_1));

        // 2. Publisher: 주행 명령 보냄
        drive_pub_ = this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(
        drive_topic, 10);

        proc_scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("/scan_processed", 10);

        // declare parameters for tuning
        this->declare_parameter("max_lidar_range", 5.0);
        this->declare_parameter("disparity_threshold", 0.3);
        this->declare_parameter("car_width", 0.8);
        this->declare_parameter("min_lidar_range", 0.2);
        this->declare_parameter("max_vel", 1.0);
        this->declare_parameter("min_vel", 0.5);
        this->declare_parameter("safety_margin", 15);
        this->declare_parameter("start_fov", 180);
        this->declare_parameter("end_fov", 900);
        this->declare_parameter("WHEELBASE", 0.33);
        this->declare_parameter("MAX_LAT_ACCEL", 6.0);
    }

    void emergency_stop()
    {
        auto drive_msg = ackermann_msgs::msg::AckermannDriveStamped();
        drive_msg.drive.speed = 0.0;
        drive_msg.drive.steering_angle = 0.0;
        
        // 로그 찍고 퍼블리시
        RCLCPP_WARN(this->get_logger(), "Emergency Stop");
        drive_pub_->publish(drive_msg);
    }

private:
    std::string lidarscan_topic = "/scan";
    std::string drive_topic = "/drive";
    /// TODO: create ROS subscribers and publishers
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr proc_scan_pub_;

    float max_lidar_range = 5.0; // meters
    float min_lidar_range = 0.2; // meters

    float disparity_threshold = 0.3; // meters
    double car_width = 0.8; 
    int safety_margin = 15; // indices
    int start_fov = 180; // degrees
    int end_fov = 900;

    double max_vel = 1.0; 
    double min_vel = 0.5;

    double WHEELBASE = 0.33;  // meter
    double MAX_LAT_ACCEL = 6.0; // 최대 횡가속도 (m/s^2)

    void preprocess_lidar(float* ranges)
    {   
        // lidar 상수들
        const int SCAN_SIZE = 1080;
        const double ANGLE_INCREMENT = 0.25 * (M_PI / 180.0);
        
        // 0. FOV 외의 데이터 제거
        for (int i = 0; i < 1080; i++) {
            if (i < start_fov || i > end_fov) {
                ranges[i] = 0.0;
            }
        }

        // 1. Inf/NaN 제거
        for (int i = 0; i < SCAN_SIZE; i++) {
            if (std::isinf(ranges[i]) || ranges[i] > max_lidar_range) {
                ranges[i] = max_lidar_range;
            }
            if (std::isnan(ranges[i])) {
                ranges[i] = min_lidar_range;
            }
        }

        // temp vec.
        // ranges를 읽어서 Disparity를 찾고, 수정은 proc_ranges에.
        std::vector<float> proc_ranges(ranges, ranges + SCAN_SIZE);

        // 3. Disparity Extender


        for (int i = start_fov + 1; i < end_fov; i++) {
            float diff = ranges[i] - ranges[i - 1];
            
            // Disparity가 발견되었을 때만 실행
            if (std::abs(diff) > disparity_threshold) {
                
                float val_to_extend = 0.0;
                int dir = 0;
                int curr_idx = 0;

                // 방향 결정
                if (diff > 0) {
                    // i-1(왼쪽)이 가깝고, i(오른쪽)가 멂 -> 오른쪽(증가 방향)으로 확장
                    val_to_extend = ranges[i - 1];
                    dir = 1;
                    curr_idx = i;
                }
                else {
                    // i(오른쪽)가 가깝고, i-1(왼쪽)이 멂 -> 왼쪽(감소 방향)으로 확장
                    val_to_extend = ranges[i];
                    dir = -1;
                    curr_idx = i - 1;
                }

                // 확장할 너비
                float angle_width = atan2(car_width / 2.0, val_to_extend);
                int index_width = static_cast<int>(angle_width / ANGLE_INCREMENT);

                // limit index_width
                if (index_width > 150) index_width = 150; // maximum extension
                if (index_width < 5) index_width = 5; // minimum extension

                // proc_ranges에 덮어씌우기
                for (int j = 0; j < index_width; j++) {
                    int idx = curr_idx + (dir * j);
                    
                    // 인덱스 범위 체크 및 "더 가까운 값으로만 덮어씌우기"
                    if (idx >= 0 && idx < SCAN_SIZE) {
                        if (proc_ranges[idx] > val_to_extend) {
                            proc_ranges[idx] = val_to_extend;
                        }
                    }
                }
            } // end if (disparity)
        } // end for (main loop)

        // 4. 처리된 데이터를 원본 배열에 반영
        for (int i = 0; i < SCAN_SIZE; i++) {
            ranges[i] = proc_ranges[i];
        }

        return;
    }

    void find_max_gap(float* ranges, int* indice)
    {   
        //함수 내에서 초기화
        indice[0] = 0; 
        indice[1] = 0; 
        
        int max_len = 0; // 현재까지 찾은 최대 길이 저장

        for (int i = start_fov; i < end_fov; i++) {
            if (ranges[i] > min_lidar_range) { // 0.0이 아니면(Free Space)
                int start_i = i;
                
                // 연속된 구간 찾기
                while (i < end_fov && ranges[i] > 0.0) {
                    i++;
                }
                int end_i = i - 1;
                int current_len = end_i - start_i;

                // 최대 길이 갱신
                if (current_len > max_len) {
                    max_len = current_len;
                    indice[0] = start_i;
                    indice[1] = end_i;
                }
            }
        }
        return;
    }

    void find_best_point(float* ranges, int* indice)
    {   
        // Start_i & end_i are start and end indicies of max-gap range, respectively
        // Return index of best point in ranges between safe_start and safe_end

        int start_i = indice[0];
        int end_i = indice[1];

        int safe_start = start_i + safety_margin;
        int safe_end = end_i - safety_margin;

        // 예외 처리: 안전 구간이 없을 때
        if (safe_start >= safe_end) {
            indice[2] = (start_i + end_i) / 2;
            return;
        }

        // avg. filtering

        // 1. find max dist.
        float max_distance = 0.0;
        for (int i = safe_start; i <= safe_end; i++) {
            if (ranges[i] > max_distance) {
                max_distance = ranges[i];
            }
        }
        // 2. find all indices with distance >= 95% of max dist.
        std::vector<int> max_indices;
        for(int i = safe_start; i <= safe_end; i++) {
            if (ranges[i] >= max_distance * 0.95) {
                max_indices.push_back(i);
            }
        }
        // 3. get avg. idx.
        long sum = 0;
        for (int idx : max_indices) sum += idx;

        if (!max_indices.empty()) {
            indice[2] = sum / max_indices.size();
        }
        else {
            indice[2] = (start_i + end_i) / 2; //exception case
        }

        return;
    }

    void lidar_callback(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg) 
    {   
        // Process each LiDAR scan as per the Follow Gap algorithm & publish an AckermannDriveStamped Message

        /// TODO:
        // Find closest point to LiDAR
        // float* ranges = const_cast<float*>(&scan_msg->ranges[0]);

        this->get_parameter("max_lidar_range", max_lidar_range);
        this->get_parameter("disparity_threshold", disparity_threshold);
        this->get_parameter("car_width", car_width);
        this->get_parameter("min_lidar_range", min_lidar_range);
        this->get_parameter("max_vel", max_vel);
        this->get_parameter("min_vel", min_vel);
        this->get_parameter("safety_margin", safety_margin);
        this->get_parameter("start_fov", start_fov);
        this->get_parameter("end_fov", end_fov);
        this->get_parameter("WHEELBASE", WHEELBASE);
        this->get_parameter("MAX_LAT_ACCEL", MAX_LAT_ACCEL);

        std::vector<float> ranges_vector = scan_msg->ranges;
        preprocess_lidar(ranges_vector.data()); // preprocess the LiDAR data by pointer of vector data

        // [시각화] 전처리된 데이터
        auto proc_scan_msg = sensor_msgs::msg::LaserScan();
        proc_scan_msg.header = scan_msg->header;
        proc_scan_msg.angle_min = scan_msg->angle_min;
        proc_scan_msg.angle_max = scan_msg->angle_max;
        proc_scan_msg.angle_increment = scan_msg->angle_increment;
        proc_scan_msg.time_increment = scan_msg->time_increment;
        proc_scan_msg.scan_time = scan_msg->scan_time;
        proc_scan_msg.range_min = scan_msg->range_min;
        proc_scan_msg.range_max = scan_msg->range_max;
        proc_scan_msg.ranges = ranges_vector; 
        
        // 퍼블리시
        proc_scan_pub_->publish(proc_scan_msg);
        
        // Find max length gap 
        int indice[3] = {0, 0, 0}; // start_i, end_i, best_i
        find_max_gap(ranges_vector.data(), indice);
        // Find the best point in the gap 
        find_best_point(ranges_vector.data(), indice);
        // Publish Drive message
        auto drive_msg = ackermann_msgs::msg::AckermannDriveStamped();

        int best_i = indice[2];
        double angle = (best_i - 540) * 0.25 * (M_PI / 180.0); // in radians
        
        
        // 1. 조향각 절대값
        double abs_angle = std::abs(angle);
        if (abs_angle < 0.01) abs_angle = 0.01; // 직진 시 무한대 방지

        // 2. 회전 반경 R = L / tan(delta)
        double radius = WHEELBASE / std::tan(abs_angle);

        // 3-1. physical 한계 속도
        double physics_vel = std::sqrt(MAX_LAT_ACCEL * radius);

        // 3-2. Gap 폭 기반 속도 조절
        int gap_width = indice[1] - indice[0];
        double gap_factor = 1.0;
        if (gap_width < 100) {           // 좁은 gap (25도 미만)
            gap_factor = 0.6;
        } 
        else if (gap_width < 200) {    // 중간 gap (50도 미만)
            gap_factor = 0.8;
        }
        else {
            gap_factor = 1.0;
        }
    
        // 3-3. 전방 거리 기반 속도 조절
        double front_distance = ranges_vector[best_i];
        double distance_factor = 1.0;
        if (front_distance < 1.5) {
            distance_factor = 0.5;
        }
        else if (front_distance < 3.0) {
            distance_factor = 0.75;
        }
        else {
            distance_factor = 1.0;
        }

        // 4. 최종 속도 결정
        double velocity = physics_vel * gap_factor * distance_factor;
        velocity = std::clamp(physics_vel, min_vel, max_vel);

        drive_msg.drive.steering_angle = angle;
        drive_msg.drive.speed = velocity;
        drive_pub_->publish(drive_msg);
        return;
    }

};

std::shared_ptr<ReactiveFollowGap> node_ptr = nullptr;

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

    //1. ROS init.
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    
    // 2. Create node & allocate to global ptr.
    node_ptr = std::make_shared<ReactiveFollowGap>();
    
    // 3. Register custom sigint handler
    signal(SIGINT, my_sigint_handler);
    
    // rclcpp::spin(std::make_shared<ReactiveFollowGap>());
    
    // 4. spin the node
    rclcpp::spin(std::static_pointer_cast<rclcpp::Node>(node_ptr));
    
    //rclcpp::shutdown();
    
    // 5. reset global ptr.
    node_ptr = nullptr; // free the pointer
    return 0;
}