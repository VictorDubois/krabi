from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch_ros.substitutions import FindPackageShare
import os
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution, TextSubstitution
from launch.substitutions import Command, LaunchConfiguration, PythonExpression

def generate_launch_description():
    isBlue_value = LaunchConfiguration('isBlue')
    xRobotPos_value = LaunchConfiguration('xRobotPos')
    yRobotPos_value = LaunchConfiguration('yRobotPos')
    zRobotOrientation_value = LaunchConfiguration('zRobotOrientation')
    use_sim_time_value = LaunchConfiguration('use_sim_time')
    hold_tirette_value = LaunchConfiguration('hold_tirette')

    isBlue_launch_arg = DeclareLaunchArgument(
        'isBlue',
        default_value='False'
    )
    xRobotPos_launch_arg = DeclareLaunchArgument(
        'xRobotPos',
        default_value='1.25'
    )
    yRobotPos_launch_arg = DeclareLaunchArgument(
        'yRobotPos',
        default_value='0.5'
    )
    zRobotOrientation_launch_arg = DeclareLaunchArgument(
        'zRobotOrientation',
        default_value='0.0'
    )
    use_sim_time_launch_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='False'
    )
    # True: the simulated tirette stays inserted until `ros2 service call /krabi_ns/pull_tirette std_srvs/srv/Trigger`
    # (time to try the recalage bordure)
    hold_tirette_launch_arg = DeclareLaunchArgument(
        'hold_tirette',
        default_value='False'
    )
    tirette_spawn = Node(package='krabi_bringup',
              executable='tirette.py',
              output='both',
              namespace="krabi_ns",
              parameters=[{"use_sim_time": use_sim_time_value},
                          {"hold_tirette": ParameterValue(hold_tirette_value, value_type=bool)}]
              )

    return LaunchDescription([use_sim_time_launch_arg, hold_tirette_launch_arg, isBlue_launch_arg, xRobotPos_launch_arg, yRobotPos_launch_arg, zRobotOrientation_launch_arg, tirette_spawn,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('krabi_description'),
                    'launch',
                    'spawn_and_bridge.launch.py'
                ])
            ])
            ,launch_arguments={
                'isBlue': isBlue_value,
                'xRobotPos': xRobotPos_value,
                'yRobotPos': yRobotPos_value,
                'zRobotOrientation_value': zRobotOrientation_value,
                "use_sim_time": use_sim_time_value
            }.items()
        )
    ])