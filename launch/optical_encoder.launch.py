from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    config_file = PathJoinSubstitution([
        FindPackageShare('optical_encoder_pkg'),
        'config',
        'optical_encoder_params.yaml'
    ])
    
    optical_encoder_node = Node(
        package='optical_encoder_pkg',
        executable='optical_encoder_node',
        name='optical_encoder_node',
        output='screen',
        parameters=[config_file]
    )
    
    return LaunchDescription([
        optical_encoder_node
    ])
