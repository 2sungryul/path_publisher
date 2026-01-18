#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cmath>
#include <vector>

class SineWavePathPublisher : public rclcpp::Node
{
public:
    SineWavePathPublisher() : Node("sine_wave_path_publisher")
    {
        // 파라미터 선언
        this->declare_parameter("start_x", 1.0);
        this->declare_parameter("start_y", 1.0);
        this->declare_parameter("end_x", 10.0);
        this->declare_parameter("end_y", 10.0);
        this->declare_parameter("amplitude", 1.5);     // 사인파의 진폭 (좌우 최대 편차)
        this->declare_parameter("num_points", 200);    // 경로 상의 점 개수
        this->declare_parameter("frame_id", "map");
        this->declare_parameter("publish_rate", 30.0); // Hz
        
        // 파라미터 가져오기
        start_x_ = this->get_parameter("start_x").as_double();
        start_y_ = this->get_parameter("start_y").as_double();
        end_x_ = this->get_parameter("end_x").as_double();
        end_y_ = this->get_parameter("end_y").as_double();
        amplitude_ = this->get_parameter("amplitude").as_double();
        num_points_ = this->get_parameter("num_points").as_int();
        frame_id_ = this->get_parameter("frame_id").as_string();
        double publish_rate = this->get_parameter("publish_rate").as_double();
        
        // Publisher 생성
        path_publisher_ = this->create_publisher<nav_msgs::msg::Path>(
            "/desired_path", 10);
        
        // 사인파 경로 생성
        generate_sine_wave_path();
        
        // 타이머 생성 (주기적으로 경로 발행)
        auto timer_period = std::chrono::milliseconds(
            static_cast<int>(1000.0 / publish_rate));
        timer_ = this->create_wall_timer(
            timer_period,
            std::bind(&SineWavePathPublisher::publish_path, this));
        
        RCLCPP_INFO(this->get_logger(), "Sine Wave Path Publisher started");
        RCLCPP_INFO(this->get_logger(), "  Start: (%.1f, %.1f)", start_x_, start_y_);
        RCLCPP_INFO(this->get_logger(), "  End: (%.1f, %.1f)", end_x_, end_y_);
        RCLCPP_INFO(this->get_logger(), "  Amplitude: %.2f", amplitude_);
        RCLCPP_INFO(this->get_logger(), "  Points: %d", num_points_);
        RCLCPP_INFO(this->get_logger(), "  Frame: %s", frame_id_.c_str());
        RCLCPP_INFO(this->get_logger(), "Publishing to topic: /desired_path");
    }

private:
    void generate_sine_wave_path()
    {
        path_msg_.header.frame_id = frame_id_;
        path_msg_.poses.clear();
        
        // 시작점과 끝점 사이의 벡터
        double dx = end_x_ - start_x_;
        double dy = end_y_ - start_y_;
        
        // 주 진행 방향의 거리와 각도
        double main_distance = std::sqrt(dx * dx + dy * dy);
        double main_angle = std::atan2(dy, dx);
        
        // 진행 방향에 수직인 방향 (사인파 진동용)
        double perp_angle = main_angle + M_PI / 2.0;
        
        std::vector<geometry_msgs::msg::PoseStamped> temp_poses;
        
        // 사인파 점 생성 (정확히 한 주기)
        for (int i = 0; i < num_points_; ++i)
        {
            // 0.0 ~ 1.0 비율
            double t = static_cast<double>(i) / static_cast<double>(num_points_ - 1);
            
            // 주 진행 방향 거리 (선형)
            double along = t * main_distance;
            
            // 수직 방향 오프셋 (사인파 한 주기: 0 → 2π)
            // sin(0) = 0 (시작점, 중앙)
            // sin(π/2) = 1 (1/4 지점, 최대)
            // sin(π) = 0 (1/2 지점, 중앙)
            // sin(3π/2) = -1 (3/4 지점, 최소)
            // sin(2π) = 0 (끝점, 중앙)
            double offset = amplitude_ * std::sin(2.0 * M_PI * t);
            
            // 시작점 기준으로 위치 계산
            double x = start_x_ + along * std::cos(main_angle) + offset * std::cos(perp_angle);
            double y = start_y_ + along * std::sin(main_angle) + offset * std::sin(perp_angle);
            
            // PoseStamped 메시지 생성
            geometry_msgs::msg::PoseStamped pose_stamped;
            pose_stamped.header.frame_id = frame_id_;
            pose_stamped.header.stamp = this->now();
            
            // 위치 설정
            pose_stamped.pose.position.x = x;
            pose_stamped.pose.position.y = y;
            pose_stamped.pose.position.z = 0.0;
            
            temp_poses.push_back(pose_stamped);
        }
        
        // 각 점의 방향(orientation) 계산
        // 현재 점에서 다음 점으로의 방향을 사용
        for (size_t i = 0; i < temp_poses.size(); ++i)
        {
            double direction;
            
            if (i < temp_poses.size() - 1) {
                // 현재 점에서 다음 점으로의 방향
                double dx_local = temp_poses[i + 1].pose.position.x - temp_poses[i].pose.position.x;
                double dy_local = temp_poses[i + 1].pose.position.y - temp_poses[i].pose.position.y;
                direction = std::atan2(dy_local, dx_local);
            } else {
                // 마지막 점: 이전 점에서 현재 점으로의 방향 사용
                double dx_local = temp_poses[i].pose.position.x - temp_poses[i - 1].pose.position.x;
                double dy_local = temp_poses[i].pose.position.y - temp_poses[i - 1].pose.position.y;
                direction = std::atan2(dy_local, dx_local);
            }
            
            // Quaternion 설정
            tf2::Quaternion q;
            q.setRPY(0.0, 0.0, direction);
            temp_poses[i].pose.orientation = tf2::toMsg(q);
            
            // 최종 경로에 추가
            path_msg_.poses.push_back(temp_poses[i]);
        }
        
        RCLCPP_INFO(this->get_logger(), 
                    "Generated sine wave path (1 period) with %zu poses", 
                    path_msg_.poses.size());
        RCLCPP_INFO(this->get_logger(),
                    "Sine wave: offset = %.2f × sin(2π × t)", amplitude_);
    }
    
    void publish_path()
    {
        // 타임스탬프 업데이트
        path_msg_.header.stamp = this->now();
        for (auto& pose : path_msg_.poses)
        {
            pose.header.stamp = this->now();
        }
        
        // 경로 발행
        path_publisher_->publish(path_msg_);
        
        // 주기적으로 로그 출력 (150회마다 = 5초마다)
        static int counter = 0;
        if (++counter % 150 == 0)
        {
            RCLCPP_INFO(this->get_logger(), 
                       "Publishing path with %zu poses", 
                       path_msg_.poses.size());
        }
    }
    
    // 멤버 변수
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    
    nav_msgs::msg::Path path_msg_;
    
    double start_x_;
    double start_y_;
    double end_x_;
    double end_y_;
    double amplitude_;
    int num_points_;
    std::string frame_id_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    
    auto node = std::make_shared<SineWavePathPublisher>();
    
    try
    {
        rclcpp::spin(node);
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Exception: %s", e.what());
    }
    
    rclcpp::shutdown();
    
    return 0;
}
