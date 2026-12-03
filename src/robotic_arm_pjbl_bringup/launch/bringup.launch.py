"""Bringup ros2_control: mock (default), Gazebo (use_sim:=true), ESP32-S3 (use_hardware:=true)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, FindExecutable, LaunchConfiguration,
                                  PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

DESC_PKG = 'robotic_arm_pjbl_description'
BRINGUP_PKG = 'robotic_arm_pjbl_bringup'


def generate_launch_description():
    use_sim = LaunchConfiguration('use_sim')
    use_hardware = LaunchConfiguration('use_hardware')
    serial_port = LaunchConfiguration('serial_port')
    rviz = LaunchConfiguration('rviz')
    world = LaunchConfiguration('world')
    sim_time = ParameterValue(use_sim, value_type=bool)

    desc_share = FindPackageShare(DESC_PKG)
    bringup_share = FindPackageShare(BRINGUP_PKG)
    controllers = PathJoinSubstitution([bringup_share, 'config', 'controllers.yaml'])
    xacro_file = PathJoinSubstitution([desc_share, 'urdf', 'robotic_arm_pjbl.urdf.xacro'])
    rviz_file = PathJoinSubstitution([desc_share, 'rviz', 'display.rviz'])
    default_world = PathJoinSubstitution([bringup_share, 'worlds', 'arm_world.sdf'])

    robot_description = ParameterValue(Command([
        FindExecutable(name='xacro'), ' ', xacro_file,
        ' use_sim:=', use_sim, ' controllers_file:=', controllers,
        ' use_hardware:=', use_hardware, ' serial_port:=', serial_port]), value_type=str)

    def spawner(name):
        return Node(package='controller_manager', executable='spawner',
                    arguments=[name, '--controller-manager-timeout', '60'],
                    parameters=[{'use_sim_time': sim_time}])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim', default_value='false',
                              description='true = Gazebo, false = mock'),
        DeclareLaunchArgument('use_hardware', default_value='false',
                              description='true = robot asli lewat ESP32-S3'),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyACM0',
                              description='port USB ESP32-S3'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='buka RViz atau tidak'),
        DeclareLaunchArgument('world', default_value=default_world,
                              description='file world Gazebo'),
        # agar Gazebo menemukan mesh package://robotic_arm_pjbl_description/...
        AppendEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH', os.path.dirname(get_package_share_directory(DESC_PKG))),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description,
                          'use_sim_time': sim_time}]),

        # mode mock hardware / ESP32-S3
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[controllers],
             remappings=[('~/robot_description', '/robot_description')],
             condition=UnlessCondition(use_sim)),

        # mode Gazebo Harmonic
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
            launch_arguments={'gz_args': ['-r ', world], 'on_exit_shutdown': 'true'}.items(),
            condition=IfCondition(use_sim)),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-topic', 'robot_description', '-name', 'robotic_arm_pjbl'],
             condition=IfCondition(use_sim)),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
             condition=IfCondition(use_sim)),

        spawner('joint_state_broadcaster'),
        spawner('arm_controller'),

        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_file],
             parameters=[{'use_sim_time': sim_time}], condition=IfCondition(rviz)),
    ])
