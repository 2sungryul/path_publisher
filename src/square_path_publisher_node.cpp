#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cmath>
#include <vector>

class SquarePathPublisher : public rclcpp::Node
{
public:
    SquarePathPublisher() : Node("square_path_publisher")
    {
        // 파라미터 선언
        this->declare_parameter("center_x", 5.5);
        this->declare_parameter("center_y", 5.5);
        this->declare_parameter("width", 6.0);        // 가로 크기
        this->declare_parameter("height", 6.0);       // 세로 크기
        this->declare_parameter("points_per_side", 25); // 각 변당 점의 개수
        this->declare_parameter("frame_id", "map");
        this->declare_parameter("publish_rate", 30.0);  // Hz
        
        // 파라미터 가져오기
        center_x_ = this->get_parameter("center_x").as_double();
        center_y_ = this->get_parameter("center_y").as_double();
        width_ = this->get_parameter("width").as_double();
        height_ = this->get_parameter("height").as_double();
        points_per_side_ = this->get_parameter("points_per_side").as_int();
        frame_id_ = this->get_parameter("frame_id").as_string();
        double publish_rate = this->get_parameter("publish_rate").as_double();
        
        // Publisher 생성
        path_publisher_ = this->create_publisher<nav_msgs::msg::Path>(
            "/desired_path", 10);
        
        // 정사각형 경로 생성
        generate_square_path();
        
        // 타이머 생성 (주기적으로 경로 발행)
        auto timer_period = std::chrono::milliseconds(
            static_cast<int>(1000.0 / publish_rate));
        timer_ = this->create_wall_timer(
            timer_period,
            std::bind(&SquarePathPublisher::publish_path, this));
        
        RCLCPP_INFO(this->get_logger(), "Square Path Publisher started");
        RCLCPP_INFO(this->get_logger(), "  Center: (%.1f, %.1f)", center_x_, center_y_);
        RCLCPP_INFO(this->get_logger(), "  Width: %.1f, Height: %.1f", width_, height_);
        RCLCPP_INFO(this->get_logger(), "  Points per side: %d", points_per_side_);
        RCLCPP_INFO(this->get_logger(), "  Frame: %s", frame_id_.c_str());
        RCLCPP_INFO(this->get_logger(), "Publishing to topic: /desired_path");
    }

private:
    void generate_square_path()
    {
        path_msg_.header.frame_id = frame_id_;
        path_msg_.poses.clear();
        
        // 정사각형의 네 꼭지점 계산
        double half_width = width_ / 2.0;
        double half_height = height_ / 2.0;
        
        // 좌하단 모서리 (시작점)
        double x_min = center_x_ - half_width;
        double y_min = center_y_ - half_height;
        double x_max = center_x_ + half_width;
        double y_max = center_y_ + half_height;
        
        // 네 변을 순서대로 생성 (반시계방향)
        // 1. 하단 변: (x_min, y_min) -> (x_max, y_min) (오른쪽으로)
        add_line_segment(x_min, y_min, x_max, y_min, 0.0);  // 방향: 0도 (오른쪽)
        
        // 2. 우측 변: (x_max, y_min) -> (x_max, y_max) (위로)
        add_line_segment(x_max, y_min, x_max, y_max, M_PI / 2.0);  // 방향: 90도 (위)
        
        // 3. 상단 변: (x_max, y_max) -> (x_min, y_max) (왼쪽으로)
        add_line_segment(x_max, y_max, x_min, y_max, M_PI);  // 방향: 180도 (왼쪽)
        
        // 4. 좌측 변: (x_min, y_max) -> (x_min, y_min) (아래로)
        add_line_segment(x_min, y_max, x_min, y_min, -M_PI / 2.0);  // 방향: -90도 (아래)
        
        // 경로를 닫기 위해 첫 번째 점을 마지막에 추가
        if (!path_msg_.poses.empty())
        {
            geometry_msgs::msg::PoseStamped first_pose = path_msg_.poses[0];
            first_pose.header.stamp = this->now();
            path_msg_.poses.push_back(first_pose);
        }
        
        RCLCPP_INFO(this->get_logger(), 
                    "Generated square path with %zu poses", 
                    path_msg_.poses.size());
    }
    
    void add_line_segment(double x_start, double y_start, 
                         double x_end, double y_end, 
                         double direction_angle)
    {
        // 시작점부터 끝점까지 균등한 간격으로 점 생성
        for (int i = 0; i < points_per_side_; ++i)
        {
            // 현재 점의 비율 (0.0 ~ 1.0)
            double t = static_cast<double>(i) / static_cast<double>(points_per_side_);
            
            // 선형 보간으로 위치 계산
            double x = x_start + t * (x_end - x_start);
            double y = y_start + t * (y_end - y_start);
            
            // PoseStamped 메시지 생성
            geometry_msgs::msg::PoseStamped pose_stamped;
            pose_stamped.header.frame_id = frame_id_;
            pose_stamped.header.stamp = this->now();
            
            // 위치 설정
            pose_stamped.pose.position.x = x;
            pose_stamped.pose.position.y = y;
            pose_stamped.pose.position.z = 0.0;
            
            // 방향(quaternion) 설정 - 진행 방향을 향하도록
            tf2::Quaternion q;
            q.setRPY(0.0, 0.0, direction_angle);
            pose_stamped.pose.orientation = tf2::toMsg(q);
            
            path_msg_.poses.push_back(pose_stamped);
        }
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
    
    double center_x_;
    double center_y_;
    double width_;
    double height_;
    int points_per_side_;
    std::string frame_id_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    
    auto node = std::make_shared<SquarePathPublisher>();
    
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
