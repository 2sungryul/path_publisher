from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Circular path publisher node
        Node(
            package='path_publisher',
            namespace='plan1',
            executable='circular_path_publisher_node',
            name='circular_path_publisher_node',
            output='screen',
            parameters=[{
                'center_x': 5.5,
                'center_y': 5.5,
                'radius': 3.0,
                'num_points': 100,
                'frame_id': 'map',
                'publish_rate': 10.0,
            }],
            remappings=[            
                ('/desired_path', '/plan1/desired_path'),             
            ]
        ),
        
        Node(
            package='path_publisher',
            namespace='plan2',
            executable='circular_path_publisher_node',
            name='circular_path_publisher_node',
            output='screen',
            parameters=[{
                'center_x': 5.5,
                'center_y': 5.5,
                'radius': 4.0,
                'num_points': 100,
                'frame_id': 'map',
                'publish_rate': 10.0,
            }],
            remappings=[            
                ('/desired_path', '/plan2/desired_path'),             
            ]
        ),
        
       
    ])
