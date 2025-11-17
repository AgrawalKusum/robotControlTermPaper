import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    pkg_name = 'multi_tb3_launcher'
    pkg_share_dir = get_package_share_directory(pkg_name)
    
    # Path to the PID configuration file
    config_file_path = os.path.join(
        pkg_share_dir,
        'config',
        'velocity_controller.yaml'
    )
    
    # Robot namespace argument (to launch three controllers: tb3_0, tb3_1, tb3_2)
    namespace = LaunchConfiguration('namespace')
    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace',
        default_value='tb3_0',
        description='Namespace of the robot'
    )

    # The PID Velocity Controller Node
    controller_node = Node(
        package=pkg_name,
        executable='velocity_controller.py',
        namespace=namespace,
        name='velocity_controller_node',
        output='screen',
        # Load parameters from the YAML file
        parameters=[config_file_path],
        # Remapping topics for the specific robot instance (e.g., /tb3_0/cmd_vel)
        remappings=[
            #('cmd_vel', [namespace, '/cmd_vel']),
            ('cmd_vel_PID_out', [namespace, '/cmd_vel']),
            ('odom', [namespace, '/odom']),
            #('cmd_vel_PID', [namespace, '/cmd_vel_PID']),
            ('wheel_commands', [namespace, '/motor_commands'])
        ]
    )

    return LaunchDescription([
        declare_namespace_cmd,
        controller_node
    ])