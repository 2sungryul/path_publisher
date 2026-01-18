from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # Launch arguments
    center_x_arg = DeclareLaunchArgument(
        'center_x',
        default_value='250.0',
        description='X coordinate of circle center'
    )
    
    center_y_arg = DeclareLaunchArgument(
        'center_y',
        default_value='250.0',
        description='Y coordinate of circle center'
    )
    
    radius_arg = DeclareLaunchArgument(
        'radius',
        default_value='50.0',
        description='Radius of the circle'
    )
    
    num_points_arg = DeclareLaunchArgument(
        'num_points',
        default_value='100',
        description='Number of points in the path'
    )
    
    frame_id_arg = DeclareLaunchArgument(
        'frame_id',
        default_value='map',
        description='Frame ID for the path'
    )
    
    publish_rate_arg = DeclareLaunchArgument(
        'publish_rate',
        default_value='1.0',
        description='Publishing rate in Hz'
    )
    
    # Node
    circular_path_publisher_node = Node(
        package='path_publisher',
        executable='circular_path_publisher_node',
        name='circular_path_publisher',
        output='screen',
        parameters=[{
            'center_x': LaunchConfiguration('center_x'),
            'center_y': LaunchConfiguration('center_y'),
            'radius': LaunchConfiguration('radius'),
            'num_points': LaunchConfiguration('num_points'),
            'frame_id': LaunchConfiguration('frame_id'),
            'publish_rate': LaunchConfiguration('publish_rate'),
        }]
    )
    
    return LaunchDescription([
        center_x_arg,
        center_y_arg,
        radius_arg,
        num_points_arg,
        frame_id_arg,
        publish_rate_arg,
        circular_path_publisher_node
    ])
