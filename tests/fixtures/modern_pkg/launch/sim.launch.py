from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    spawn = Node(package='ros_gz_sim', executable='create', arguments=['-name', 'bot', '-topic', 'robot_description'])
    return LaunchDescription([spawn])
