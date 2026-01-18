#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cmath>
#include <vector>

class StraightPathPublisher : public rclcpp::Node
{
public:
    StraightPathPublisher() : Node("straight_path_publisher")
    {
        // 파라미터 선언
        this->declare_parameter("start_x", 1.0);
        this->declare_parameter("start_y", 1.0);
        this->declare_parameter("end_x", 10.0);
        this->declare_parameter("end_y", 10.0);
        this->declare_parameter("num_points", 100);  // 경로 상의 점 개수
        this->declare_parameter("frame_id", "map");
        this->declare_parameter("publish_rate", 30.0);  // Hz
        
        // 파라미터 가져오기
        start_x_ = this->get_parameter("start_x").as_double();
        start_y_ = this->get_parameter("start_y").as_double();
        end_x_ = this->get_parameter("end_x").as_double();
        end_y_ = this->get_parameter("end_y").as_double();
        num_points_ = this->get_parameter("num_points").as_int();
        frame_id_ = this->get_parameter("frame_id").as_string();
        double publish_rate = this->get_parameter("publish_rate").as_double();
        
        // Publisher 생성
        path_publisher_ = this->create_publisher<nav_msgs::msg::Path>(
            "/desired_path", 10);
        
        // 직선 경로 생성
        generate_straight_path();
        
        // 타이머 생성 (주기적으로 경로 발행)
        auto timer_period = std::chrono::milliseconds(
            static_cast<int>(1000.0 / publish_rate));
        timer_ = this->create_wall_timer(
            timer_period,
            std::bind(&StraightPathPublisher::publish_path, this));
        
        RCLCPP_INFO(this->get_logger(), "Straight Path Publisher started");
        RCLCPP_INFO(this->get_logger(), "  Start: (%.1f, %.1f)", start_x_, start_y_);
        RCLCPP_INFO(this->get_logger(), "  End: (%.1f, %.1f)", end_x_, end_y_);
        RCLCPP_INFO(this->get_logger(), "  Distance: %.2f", calculate_distance());
        RCLCPP_INFO(this->get_logger(), "  Direction: %.2f degrees", 
                    calculate_direction() * 180.0 / M_PI);
        RCLCPP_INFO(this->get_logger(), "  Points: %d", num_points_);
        RCLCPP_INFO(this->get_logger(), "  Frame: %s", frame_id_.c_str());
        RCLCPP_INFO(this->get_logger(), "Publishing to topic: /desired_path");
    }

private:
    double calculate_distance()
    {
        double dx = end_x_ - start_x_;
        double dy = end_y_ - start_y_;
        return std::sqrt(dx * dx + dy * dy);
    }
    
    double calculate_direction()
    {
        // 시작점에서 끝점으로의 방향 각도 계산
        double dx = end_x_ - start_x_;
        double dy = end_y_ - start_y_;
        return std::atan2(dy, dx);
    }
    
    void generate_straight_path()
    {
        path_msg_.header.frame_id = frame_id_;
        path_msg_.poses.clear();
        
        // 방향 각도 계산
        double direction = calculate_direction();
        
        // 시작점부터 끝점까지 균등한 간격으로 점 생성
        for (int i = 0; i < num_points_; ++i)
        {
            // 현재 점의 비율 (0.0 ~ 1.0)
            double t = static_cast<double>(i) / static_cast<double>(num_points_ - 1);
            
            // 선형 보간으로 위치 계산
            double x = start_x_ + t * (end_x_ - start_x_);
            double y = start_y_ + t * (end_y_ - start_y_);
            
            // PoseStamped 메시지 생성
            geometry_msgs::msg::PoseStamped pose_stamped;
            pose_stamped.header.frame_id = frame_id_;
            pose_stamped.header.stamp = this->now();
            
            // 위치 설정
            pose_stamped.pose.position.x = x;
            pose_stamped.pose.position.y = y;
            pose_stamped.pose.position.z = 0.0;
            
            // 방향(quaternion) 설정 - 끝점을 향하는 방향
            tf2::Quaternion q;
            q.setRPY(0.0, 0.0, direction);
            pose_stamped.pose.orientation = tf2::toMsg(q);
            
            path_msg_.poses.push_back(pose_stamped);
        }
        
        RCLCPP_INFO(this->get_logger(), 
                    "Generated straight path with %zu poses", 
                    path_msg_.poses.size());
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
    int num_points_;
    std::string frame_id_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    
    auto node = std::make_shared<StraightPathPublisher>();
    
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
