from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Circular path publisher
        Node(
            package='path_publisher',
            executable='circular_path_publisher_node',
            name='circular_path_publisher',
            output='screen',
            parameters=[{
                'center_x': 250.0,
                'center_y': 250.0,
                'radius': 50.0,
                'num_points': 100,
                'frame_id': 'map',
                'publish_rate': 1.0,
            }]
        ),
        
        # RViz2 for visualization
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', '$(find path_publisher)/config/path_view.rviz']
        )
    ])
