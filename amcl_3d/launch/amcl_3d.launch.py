from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def amcl_3d_node(context):
    # extra_param_file is loaded after param_file and overrides it
    param_files = [LaunchConfiguration('param_file').perform(context)]
    extra_param_file = LaunchConfiguration('extra_param_file').perform(context)
    if extra_param_file:
        param_files.append(extra_param_file)
    return [Node(
        package='amcl_3d',
        executable='amcl_3d_node',
        name='amcl_3d',
        output='screen',
        parameters=param_files + [{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        remappings=[
            ('~/input/map', LaunchConfiguration('input_map')),
            ('~/input/points', LaunchConfiguration('input_points')),
            ('~/input/odom', LaunchConfiguration('input_odom')),
            ('~/input/imu', LaunchConfiguration('input_imu')),
            ('~/input/initialpose', LaunchConfiguration('input_initialpose')),
            ('~/input/pose', LaunchConfiguration('input_pose')),
        ],
    )]


def generate_launch_description():
    share = FindPackageShare('amcl_3d')
    arguments = [
        DeclareLaunchArgument('param_file', default_value=PathJoinSubstitution(
            [share, 'config', 'amcl_3d.param.yaml'])),
        # overrides of param_file, e.g. the vehicle preset: config/vehicle.param.yaml
        DeclareLaunchArgument('extra_param_file', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('input_map', default_value='/map_points'),
        DeclareLaunchArgument('input_points', default_value='/points'),
        DeclareLaunchArgument('input_odom', default_value='/odom'),
        DeclareLaunchArgument('input_imu', default_value='/imu'),
        DeclareLaunchArgument('input_initialpose', default_value='/initialpose'),
        # absolute pose input (e.g. GNSS), used if pose_input.enabled
        DeclareLaunchArgument('input_pose', default_value='/pose_with_covariance'),
    ]

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', PathJoinSubstitution([share, 'rviz', 'amcl_3d.rviz'])],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription(arguments + [OpaqueFunction(function=amcl_3d_node), rviz])
