cmake_minimum_required(VERSION 3.8)
project(path_publisher)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

include_directories(include)

# circular_path_publisher_node executable
add_executable(circular_path_publisher_node src/circular_path_publisher_node.cpp)
ament_target_dependencies(circular_path_publisher_node 
  rclcpp 
  nav_msgs
  geometry_msgs
  tf2
  tf2_geometry_msgs
)

# square_path_publisher_node executable
add_executable(square_path_publisher_node src/square_path_publisher_node.cpp)
ament_target_dependencies(square_path_publisher_node 
  rclcpp 
  nav_msgs
  geometry_msgs
  tf2
  tf2_geometry_msgs
)

# rounded_square_path_publisher_node executable
add_executable(rounded_square_path_publisher_node src/rounded_square_path_publisher_node.cpp)
ament_target_dependencies(rounded_square_path_publisher_node 
  rclcpp 
  nav_msgs
  geometry_msgs
  tf2
  tf2_geometry_msgs
)

# rounded_square_path_publisher_node executable
add_executable(straight_path_publisher_node src/straight_path_publisher_node.cpp)
ament_target_dependencies(straight_path_publisher_node 
  rclcpp 
  nav_msgs
  geometry_msgs
  tf2
  tf2_geometry_msgs
)

# s_curve_square_path_publisher_node executable
add_executable(s_curve_path_publisher_node src/s_curve_path_publisher_node.cpp)
ament_target_dependencies(s_curve_path_publisher_node 
  rclcpp 
  nav_msgs
  geometry_msgs
  tf2
  tf2_geometry_msgs
)

# sine_wave_square_path_publisher_node executable
add_executable(sine_wave_path_publisher_node src/sine_wave_path_publisher_node.cpp)
ament_target_dependencies(sine_wave_path_publisher_node 
  rclcpp 
  nav_msgs
  geometry_msgs
  tf2
  tf2_geometry_msgs
)

install(TARGETS
  circular_path_publisher_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  square_path_publisher_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  rounded_square_path_publisher_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  straight_path_publisher_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  s_curve_path_publisher_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  sine_wave_path_publisher_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
