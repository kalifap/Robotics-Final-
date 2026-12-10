import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    gz_share = get_package_share_directory('gazebo_ros')
    tb3_launch_dir = os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'launch')
    default_world = os.path.expanduser('~/dynamic_logistics_warehouse/worlds/warehouse_static.world')
    avoid_script = os.path.expanduser('~/robot_ws/scripts/obstacle_avoidance.py')
    launch_src = PythonLaunchDescriptionSource

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument('x_pose', default_value='-3.0'),
        DeclareLaunchArgument('y_pose', default_value='-2.0'),
        IncludeLaunchDescription(
            launch_src(os.path.join(gz_share, 'launch', 'gzserver.launch.py')),
            launch_arguments={'world': LaunchConfiguration('world')}.items(),
        ),
        IncludeLaunchDescription(
            launch_src(os.path.join(gz_share, 'launch', 'gzclient.launch.py'))
        ),
        IncludeLaunchDescription(
            launch_src(os.path.join(tb3_launch_dir, 'robot_state_publisher.launch.py')),
            launch_arguments={'use_sim_time': 'true'}.items(),
        ),
        IncludeLaunchDescription(
            launch_src(os.path.join(tb3_launch_dir, 'spawn_turtlebot3.launch.py')),
            launch_arguments={
                'x_pose': LaunchConfiguration('x_pose'),
                'y_pose': LaunchConfiguration('y_pose'),
            }.items(),
        ),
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
