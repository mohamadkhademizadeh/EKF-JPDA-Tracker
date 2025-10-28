from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(package='ekf_jpda', executable='tracker', output='screen',
             parameters=['configs/tracker.yaml']),
    ])
