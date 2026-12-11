from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    namespace = LaunchConfiguration('robot_namespace')
    fixed = ParameterValue(LaunchConfiguration('fixed_lidar_transform'), value_type=bool)
    duration = ParameterValue(LaunchConfiguration('exploration_seconds'), value_type=float)
    model = LaunchConfiguration('model_path')
    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value='TTB06'),
        DeclareLaunchArgument('fixed_lidar_transform', default_value='true'),
        DeclareLaunchArgument('exploration_seconds', default_value='30.0'),
        DeclareLaunchArgument('detector', default_value='true'),
        DeclareLaunchArgument('model_path', default_value=PathJoinSubstitution([
            FindPackageShare('object_detection'), 'config', 'gaussian_model_provisional.yaml'])),
        Node(package='boomarang', executable='slam_node', namespace=namespace,
             output='screen', parameters=[{'fixed_lidar_transform': fixed, 'map_frame': 'map'}]),
        Node(package='navigation', executable='mission_fsm', namespace=namespace,
             output='screen', parameters=[{'global_frame': 'map', 'exploration_seconds': duration,
                                           'return_on_detection': True}]),
        Node(package='navigation', executable='path_controller', namespace=namespace,
             output='screen', parameters=[{'global_frame': 'map', 'fixed_lidar_transform': fixed,
                                           'max_velocity': 0.25, 'cmd_vel_topic': 'return_cmd_vel',
                                           'rotation_clearance': 0.25, 'stop_distance': 0.30}]),
        Node(package='navigation', executable='exploration_node', namespace=namespace, output='screen'),
        Node(package='navigation', executable='velocity_gate', namespace=namespace, output='screen'),
        Node(package='object_detection', executable='pink_detector', namespace=namespace,
             output='screen', condition=IfCondition(LaunchConfiguration('detector')),
             parameters=[{'model_path': model, 'posterior_threshold': 0.60, 'publish_debug': True}]),
    ])
