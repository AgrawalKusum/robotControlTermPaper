import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    
    # Set the robot model (must be done before any XACRO parsing)
    # Using 'waffle_pi' is generally recommended for navigation
    set_model_env = SetEnvironmentVariable('TURTLEBOT3_MODEL', 'waffle_pi')
    
    # Get the share directory for this package
    pkg_dir = get_package_share_directory('multi_tb3_launcher')
    
    # 1. Launch the Gazebo Harmonic Simulator
    # We use the built-in launch file from 'ros_gz_sim'
    world_path = os.path.join(pkg_dir, 'worlds', 'eight_rooms.world')

    gz_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'),
                        'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f"-r {world_path}"}.items(),
    )

    # 2. Path to the individual robot spawner
    spawn_tb3_launch = os.path.join(pkg_dir, 'launch', 'spawn_tb3.launch.py')
    velocity_control_launch = os.path.join(pkg_dir, 'launch', 'velocity_control.launch.py')
    # 3. List of robots with unique names and starting poses (x, y, yaw)
    robots = [
        # Robot 1: Center of Room (0, 0)
        {'name': 'tb3_0', 'x_pose': '2.0', 'y_pose': '5.0', 'yaw_pose': '0.0'},
        # Robot 2: Center of Room (0, 1)
        {'name': 'tb3_1', 'x_pose': '2.0', 'y_pose': '2.0', 'yaw_pose': '1.57'}, # Facing East/Right
        # Robot 3: Center of Room (1, 0)
        {'name': 'tb3_2', 'x_pose': '6.0', 'y_pose': '6.0', 'yaw_pose': '-1.57'}, # Facing West/Left
    ]

    # Create launch actions for each robot
    spawn_robot_cmds = []
    for robot in robots:
        spawn_robot_cmds.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(spawn_tb3_launch),
                launch_arguments={
                    'robot_name': robot['name'],
                    'x_pose': robot['x_pose'],
                    'y_pose': robot['y_pose'],
                    'yaw_pose': robot['yaw_pose'],
                }.items()
            )
        )
        spawn_robot_cmds.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(velocity_control_launch),
                launch_arguments={
                    'namespace': robot['name'],
                }.items()
            )
        )

    # Combine all launch actions
    ld = LaunchDescription()
    ld.add_action(set_model_env)
    ld.add_action(gz_sim_launch)
    
    for cmd in spawn_robot_cmds:
        ld.add_action(cmd)

    return ld