#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cmath>
#include <vector>

class CircularPathPublisher : public rclcpp::Node
{
public:
    CircularPathPublisher() : Node("circular_path_publisher")
    {
        // 파라미터 선언
        this->declare_parameter("center_x", 5.5);
        this->declare_parameter("center_y", 5.5);
        this->declare_parameter("radius", 3.0);
        this->declare_parameter("num_points", 100);
        this->declare_parameter("frame_id", "map");
        this->declare_parameter("publish_rate", 30.0);  // Hz
        
        // 파라미터 가져오기
        center_x_ = this->get_parameter("center_x").as_double();
        center_y_ = this->get_parameter("center_y").as_double();
        radius_ = this->get_parameter("radius").as_double();
        num_points_ = this->get_parameter("num_points").as_int();
        frame_id_ = this->get_parameter("frame_id").as_string();
        double publish_rate = this->get_parameter("publish_rate").as_double();
        
        // Publisher 생성
        path_publisher_ = this->create_publisher<nav_msgs::msg::Path>(
            "/desired_path", 10);
        
        // 원형 경로 생성
        generate_circular_path();
        
        // 타이머 생성 (주기적으로 경로 발행)
        auto timer_period = std::chrono::milliseconds(
            static_cast<int>(1000.0 / publish_rate));
        timer_ = this->create_wall_timer(
            timer_period,
            std::bind(&CircularPathPublisher::publish_path, this));
        
        RCLCPP_INFO(this->get_logger(), "Circular Path Publisher started");
        RCLCPP_INFO(this->get_logger(), "  Center: (%.1f, %.1f)", center_x_, center_y_);
        RCLCPP_INFO(this->get_logger(), "  Radius: %.1f", radius_);
        RCLCPP_INFO(this->get_logger(), "  Points: %d", num_points_);
        RCLCPP_INFO(this->get_logger(), "  Frame: %s", frame_id_.c_str());
        RCLCPP_INFO(this->get_logger(), "Publishing to topic: /desired_path");
    }

private:
    void generate_circular_path()
    {
        path_msg_.header.frame_id = frame_id_;
        path_msg_.poses.clear();
        
        // 원형 경로의 점들을 생성 (반시계방향)
        for (int i = 0; i < num_points_; ++i)
        {
            double angle = 2.0 * M_PI * i / num_points_;
            
            // 원 위의 점 계산
            double x = center_x_ + radius_ * cos(angle);
            double y = center_y_ + radius_ * sin(angle);
            
            // 다음 점으로의 방향 계산 (접선 방향)
            //double next_angle = 2.0 * M_PI * (i + 1) / num_points_;
            //double tangent_angle = next_angle+M_PI/2;  // 접선 각도
            double tangent_angle = angle+M_PI/2.0;  // 접선 각도
            
            // PoseStamped 메시지 생성
            geometry_msgs::msg::PoseStamped pose_stamped;
            pose_stamped.header.frame_id = frame_id_;
            pose_stamped.header.stamp = this->now();
            
            // 위치 설정
            pose_stamped.pose.position.x = x;
            pose_stamped.pose.position.y = y;
            pose_stamped.pose.position.z = 0.0;
            
            // 방향(quaternion) 설정 - 접선 방향을 향하도록
            tf2::Quaternion q;
            q.setRPY(0.0, 0.0, tangent_angle);
            pose_stamped.pose.orientation = tf2::toMsg(q);
            
            path_msg_.poses.push_back(pose_stamped);
        }
        
        // 경로를 닫기 위해 첫 번째 점을 마지막에 추가
        if (!path_msg_.poses.empty())
        {
            geometry_msgs::msg::PoseStamped first_pose = path_msg_.poses[0];
            first_pose.header.stamp = this->now();
            path_msg_.poses.push_back(first_pose);
        }
        
        RCLCPP_INFO(this->get_logger(), 
                    "Generated circular path with %zu poses", 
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
        
        // 주기적으로 로그 출력 (5초마다)
        static int counter = 0;
        if (++counter % 5 == 0)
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
    
    double center_x_;
    double center_y_;
    double radius_;
    int num_points_;
    std::string frame_id_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    
    auto node = std::make_shared<CircularPathPublisher>();
    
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
