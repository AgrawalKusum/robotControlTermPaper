import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import xacro


def launch_setup(context, *args, **kwargs):

    robot_name = LaunchConfiguration('robot_name').perform(context)
    x_pose = LaunchConfiguration('x_pose').perform(context)
    y_pose = LaunchConfiguration('y_pose').perform(context)
    yaw_pose = LaunchConfiguration('yaw_pose').perform(context)

    pkg_dir = get_package_share_directory("multi_tb3_launcher")

    xacro_path = os.path.join(
        pkg_dir,
        "urdf",
        "tb3_waffle_pi_custom.xacro"   # ← EXACT NAME OF YOUR FILE
    )


    # Load xacro with namespace argument
    urdf_doc = xacro.process_file(
        xacro_path,
        mappings={"namespace": f"{robot_name}_"}  # << prefix every link/joint automatically
    )

    robot_description_xml = urdf_doc.toxml()

    # -------------------------------------------------------
    # Robot State Publisher (uses the same prefixed URDF!)
    # -------------------------------------------------------
    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace=robot_name,
        output="screen",
        parameters=[
            {"robot_description": robot_description_xml},
            {"use_sim_time": True},
            {"frame_prefix": f"{robot_name}/"},
        ],
    )

    # -------------------------------------------------------
    # Gazebo spawn entity
    # -------------------------------------------------------
    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-name", robot_name,
            "-string", robot_description_xml,
            "-allow_renaming", "false",
            "-x", x_pose,
            "-y", y_pose,
            "-z", "0.01",
            "-Y", yaw_pose,
        ],
    )

    # -------------------------------------------------------
    # Bridges (namespaced)
    # -------------------------------------------------------
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        namespace=robot_name,
        output="screen",
        parameters=[{"use_sim_time": True}],
        arguments=[
            ["/cmd_vel_PID@geometry_msgs/msg/Twist@gz.msgs.Twist"],
            ["/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan"],
            ["/odom@nav_msgs/msg/Odometry@gz.msgs.Odometry"],
            ["/tf@tf2_msgs/msg/TFMessage@gz.msgs.Transform"],
        ],
    )

    return [rsp, spawn, bridge]


def generate_launch_description():

    return LaunchDescription([
        DeclareLaunchArgument("robot_name"),
        DeclareLaunchArgument("x_pose"),
        DeclareLaunchArgument("y_pose"),
        DeclareLaunchArgument("yaw_pose"),
        OpaqueFunction(function=launch_setup),
    ])
