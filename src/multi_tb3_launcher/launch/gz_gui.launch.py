from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    """Launches the standalone Gazebo Client (GUI) to connect to the running server."""
    return LaunchDescription([
        # This node executes the Gazebo client executable
        Node(
            package='ros_gz_sim',
            executable='gz_gui',
            name='gz_gui',
            output='screen'
        )
    ])