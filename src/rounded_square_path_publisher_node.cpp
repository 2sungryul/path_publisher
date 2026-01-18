#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cmath>
#include <vector>

class RoundedSquarePathPublisher : public rclcpp::Node
{
public:
    RoundedSquarePathPublisher() : Node("rounded_square_path_publisher")
    {
        // 파라미터 선언
        this->declare_parameter("center_x", 5.5);
        this->declare_parameter("center_y", 5.5);
        this->declare_parameter("width", 6.0);        // 가로 크기
        this->declare_parameter("height", 6.0);       // 세로 크기
        this->declare_parameter("corner_radius", 0.5); // 모서리 반지름
        this->declare_parameter("points_per_side", 25); // 각 직선 변당 점의 개수
        this->declare_parameter("points_per_corner", 15); // 각 모서리당 점의 개수
        this->declare_parameter("frame_id", "map");
        this->declare_parameter("publish_rate", 30.0);  // Hz
        
        // 파라미터 가져오기
        center_x_ = this->get_parameter("center_x").as_double();
        center_y_ = this->get_parameter("center_y").as_double();
        width_ = this->get_parameter("width").as_double();
        height_ = this->get_parameter("height").as_double();
        corner_radius_ = this->get_parameter("corner_radius").as_double();
        points_per_side_ = this->get_parameter("points_per_side").as_int();
        points_per_corner_ = this->get_parameter("points_per_corner").as_int();
        frame_id_ = this->get_parameter("frame_id").as_string();
        double publish_rate = this->get_parameter("publish_rate").as_double();
        
        // Publisher 생성
        path_publisher_ = this->create_publisher<nav_msgs::msg::Path>(
            "/desired_path", 10);
        
        // 라운드 정사각형 경로 생성
        generate_rounded_square_path();
        
        // 타이머 생성 (주기적으로 경로 발행)
        auto timer_period = std::chrono::milliseconds(
            static_cast<int>(1000.0 / publish_rate));
        timer_ = this->create_wall_timer(
            timer_period,
            std::bind(&RoundedSquarePathPublisher::publish_path, this));
        
        RCLCPP_INFO(this->get_logger(), "Rounded Square Path Publisher started");
        RCLCPP_INFO(this->get_logger(), "  Center: (%.1f, %.1f)", center_x_, center_y_);
        RCLCPP_INFO(this->get_logger(), "  Width: %.1f, Height: %.1f", width_, height_);
        RCLCPP_INFO(this->get_logger(), "  Corner Radius: %.2f", corner_radius_);
        RCLCPP_INFO(this->get_logger(), "  Points per side: %d", points_per_side_);
        RCLCPP_INFO(this->get_logger(), "  Points per corner: %d", points_per_corner_);
        RCLCPP_INFO(this->get_logger(), "  Frame: %s", frame_id_.c_str());
        RCLCPP_INFO(this->get_logger(), "Publishing to topic: /desired_path");
    }

private:
    void generate_rounded_square_path()
    {
        path_msg_.header.frame_id = frame_id_;
        path_msg_.poses.clear();
        
        // 정사각형의 반 크기
        double half_width = width_ / 2.0;
        double half_height = height_ / 2.0;
        
        // 모서리 반지름이 너무 크면 조정
        double max_radius = std::min(half_width, half_height);
        if (corner_radius_ > max_radius) {
            RCLCPP_WARN(this->get_logger(), 
                       "Corner radius %.2f is too large, adjusting to %.2f", 
                       corner_radius_, max_radius);
            corner_radius_ = max_radius;
        }
        
        // 정사각형의 외곽 좌표
        double x_min = center_x_ - half_width;
        double y_min = center_y_ - half_height;
        double x_max = center_x_ + half_width;
        double y_max = center_y_ + half_height;
        
        // 라운드 코너를 위한 조정된 좌표
        // 직선 구간은 모서리 반지름만큼 안쪽에서 시작/종료
        double x_min_r = x_min + corner_radius_;  // 왼쪽 + 반지름
        double x_max_r = x_max - corner_radius_;  // 오른쪽 - 반지름
        double y_min_r = y_min + corner_radius_;  // 아래 + 반지름
        double y_max_r = y_max - corner_radius_;  // 위 - 반지름
        
        // 경로 생성 (반시계방향)
        
        // 1. 하단 직선: (x_min_r, y_min) -> (x_max_r, y_min)
        add_line_segment(x_min_r, y_min, x_max_r, y_min, 0.0);
        
        // 2. 우하단 라운드 코너: 중심 (x_max_r, y_min_r), 반지름 corner_radius_
        //    시작 각도: -90도 (270도), 끝 각도: 0도
        add_arc_segment(x_max_r, y_min_r, corner_radius_, 
                       -M_PI / 2.0, 0.0);
        
        // 3. 우측 직선: (x_max, y_min_r) -> (x_max, y_max_r)
        add_line_segment(x_max, y_min_r, x_max, y_max_r, M_PI / 2.0);
        
        // 4. 우상단 라운드 코너: 중심 (x_max_r, y_max_r)
        //    시작 각도: 0도, 끝 각도: 90도
        add_arc_segment(x_max_r, y_max_r, corner_radius_, 
                       0.0, M_PI / 2.0);
        
        // 5. 상단 직선: (x_max_r, y_max) -> (x_min_r, y_max)
        add_line_segment(x_max_r, y_max, x_min_r, y_max, M_PI);
        
        // 6. 좌상단 라운드 코너: 중심 (x_min_r, y_max_r)
        //    시작 각도: 90도, 끝 각도: 180도
        add_arc_segment(x_min_r, y_max_r, corner_radius_, 
                       M_PI / 2.0, M_PI);
        
        // 7. 좌측 직선: (x_min, y_max_r) -> (x_min, y_min_r)
        add_line_segment(x_min, y_max_r, x_min, y_min_r, -M_PI / 2.0);
        
        // 8. 좌하단 라운드 코너: 중심 (x_min_r, y_min_r)
        //    시작 각도: 180도, 끝 각도: 270도
        add_arc_segment(x_min_r, y_min_r, corner_radius_, 
                       M_PI, 3.0 * M_PI / 2.0);
        
        // 경로를 닫기 위해 첫 번째 점을 마지막에 추가
        if (!path_msg_.poses.empty())
        {
            geometry_msgs::msg::PoseStamped first_pose = path_msg_.poses[0];
            first_pose.header.stamp = this->now();
            path_msg_.poses.push_back(first_pose);
        }
        
        RCLCPP_INFO(this->get_logger(), 
                    "Generated rounded square path with %zu poses", 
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
            
            add_pose_to_path(x, y, direction_angle);
        }
    }
    
    void add_arc_segment(double center_x, double center_y, double radius,
                        double start_angle, double end_angle)
    {
        // 원호를 따라 점 생성
        for (int i = 0; i < points_per_corner_; ++i)
        {
            // 현재 각도 계산 (선형 보간)
            double t = static_cast<double>(i) / static_cast<double>(points_per_corner_);
            double angle = start_angle + t * (end_angle - start_angle);
            
            // 원 위의 점 계산
            double x = center_x + radius * cos(angle);
            double y = center_y + radius * sin(angle);
            
            // 접선 방향 계산 (원의 접선은 반지름에 수직이므로 각도 + 90도)
            double tangent_angle = angle + M_PI / 2.0;
            
            add_pose_to_path(x, y, tangent_angle);
        }
    }
    
    void add_pose_to_path(double x, double y, double theta)
    {
        // PoseStamped 메시지 생성
        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header.frame_id = frame_id_;
        pose_stamped.header.stamp = this->now();
        
        // 위치 설정
        pose_stamped.pose.position.x = x;
        pose_stamped.pose.position.y = y;
        pose_stamped.pose.position.z = 0.0;
        
        // 방향(quaternion) 설정
        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, theta);
        pose_stamped.pose.orientation = tf2::toMsg(q);
        
        path_msg_.poses.push_back(pose_stamped);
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
    double corner_radius_;
    int points_per_side_;
    int points_per_corner_;
    std::string frame_id_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    
    auto node = std::make_shared<RoundedSquarePathPublisher>();
    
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
