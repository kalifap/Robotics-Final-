import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    gz = get_package_share_directory('gazebo_ros')
    tb3 = os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'launch')
    default_world = os.path.expanduser('~/robot_ws/warehouse/worlds/warehouse_shelves.world')
    # Path to the obstacle avoidance script (adjust if you keep it elsewhere)
    avoid_script = os.path.expanduser('~/robot_ws/warehouse/obstacle_avoidance.py')
    src = PythonLaunchDescriptionSource

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument('x_pose', default_value='-3.0'),
        DeclareLaunchArgument('y_pose', default_value='-2.0'),
        IncludeLaunchDescription(
            src(os.path.join(gz, 'launch', 'gzserver.launch.py')),
            launch_arguments={'world': LaunchConfiguration('world')}.items(),
        ),
        IncludeLaunchDescription(
            src(os.path.join(gz, 'launch', 'gzclient.launch.py'))
        ),
        IncludeLaunchDescription(
            src(os.path.join(tb3, 'robot_state_publisher.launch.py')),
            launch_arguments={'use_sim_time': 'true'}.items(),
        ),
        IncludeLaunchDescription(
            src(os.path.join(tb3, 'spawn_turtlebot3.launch.py')),
            launch_arguments={
                'x_pose': LaunchConfiguration('x_pose'),
                'y_pose': LaunchConfiguration('y_pose'),
            }.items(),
        ),
        # Start avoidance a few seconds later so the robot and LiDAR exist first
        TimerAction(
            period=5.0,
            actions=[
                ExecuteProcess(
                    cmd=['python3', avoid_script, '--ros-args', '-p', 'use_sim_time:=true'],
                    output='screen',
                )
            ],
        ),
    ])
