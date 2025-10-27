import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, EnvironmentVariable, Command

from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

# --- Helper function for dynamic setup ---
def launch_setup(context, *args, **kwargs):
    # 1. Get Arguments
    robot_name_sub = LaunchConfiguration('robot_name')
    robot_name = robot_name_sub.perform(context)
    x_pose = LaunchConfiguration('x_pose').perform(context)
    y_pose = LaunchConfiguration('y_pose').perform(context)
    yaw_pose = LaunchConfiguration('yaw_pose').perform(context)
    
    # Get model (e.g., 'waffle_pi')
    turtlebot_model = os.environ.get('TURTLEBOT3_MODEL', 'waffle_pi')

    # 2. Path to the static URDF file
    turtlebot3_description_dir = get_package_share_directory('turtlebot3_description')
    
    # Construct the final path: .../urdf/turtlebot3_waffle_pi.urdf
    urdf_file_path = os.path.join(
        turtlebot3_description_dir,
        'urdf',
        f'turtlebot3_{turtlebot_model}.urdf'
    )

    # Use the 'cat' shell command to read the file content
    robot_desc_content = Command([
        'cat ', urdf_file_path
    ])

    # 3. Robot State Publisher Node
    start_robot_state_publisher_cmd = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        namespace=robot_name_sub,
        parameters=[
            {'robot_description': robot_desc_content}, 
            {'use_sim_time': True},
            # *** FIX 1: Set frame_prefix as a single string substitution ***
            {'frame_prefix': [robot_name_sub, '/']}, 
        ],
        remappings=[
            ('joint_states', 'joint_states') # Namespaced joint_states topic
        ]
    )

    # 4. Spawn Entity Node
    spawn_entity_cmd = Node(
        package='ros_gz_sim', 
        executable='create',
        arguments=[
            '-name', robot_name_sub,
            '-topic', 'robot_description',
            '-x', x_pose,
            '-y', y_pose,
            '-z', '0.01',
            '-Y', yaw_pose,
            # *** FIX 2: Use the model's name directly as the namespace flag, NOT -R ***
            # The ros_gz_sim create tool takes the model name as a namespace hint
            '-allow_renaming', 'true',
            '-file', urdf_file_path
        ],
        output='screen'
    )

    # This bridge is crucial for control (cmd_vel) and sensing (odom, scan)
    ros_gz_bridge_cmd = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        namespace=robot_name_sub,
        parameters=[{'use_sim_time': True}],
        arguments=[
            # Actuator Bridge: ROS cmd_vel (Twist) -> Gazebo cmd_vel (Twist)
            # ROS: /tb3_X/cmd_vel -> GZ: /model/tb3_X/cmd_vel
            ['/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist'],

            # Sensor Bridge: Gazebo scan (LaserScan) -> ROS scan (LaserScan)
            # ROS: /tb3_X/scan -> GZ: /world/eight_rooms_world/model/tb3_X/scan
            ['/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan'],

            # State Bridge: Gazebo odom (Odometry) -> ROS odom (Odometry)
            # ROS: /tb3_X/odom -> GZ: /world/eight_rooms_world/model/tb3_X/odometry
            ['/odom@nav_msgs/msg/Odometry@gz.msgs.Odometry'],
            
            # State Bridge: Gazebo /tf -> ROS /tf
            # Required for visualization and navigation stacks
            ['/tf@tf2_msgs/msg/TFMessage@gz.msgs.Transform'],
        ]
    )
    
    return [
        start_robot_state_publisher_cmd,
        spawn_entity_cmd,
        ros_gz_bridge_cmd
    ]


def generate_launch_description():
    # 1. Declare Arguments
    declared_arguments = [
        DeclareLaunchArgument('robot_name', default_value='tb3', description='The unique name and namespace for the robot.'),
        DeclareLaunchArgument('x_pose', default_value='0.0', description='The X coordinate for spawning.'),
        DeclareLaunchArgument('y_pose', default_value='0.0', description='The Y coordinate for spawning.'),
        DeclareLaunchArgument('yaw_pose', default_value='0.0', description='The yaw orientation for spawning.'),
    ]
    
    # 2. Use OpaqueFunction to execute the dynamic setup function
    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])