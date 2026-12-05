from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    shared = {
        "odom_topic": LaunchConfiguration("odom_topic"),
        "odom_child_frame": LaunchConfiguration("odom_child_frame"),
        "base_frame": LaunchConfiguration("base_frame"),
        "max_observation_age_s": ParameterValue(
            LaunchConfiguration("max_observation_age_s"), value_type=float
        ),
        "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
    }
    return LaunchDescription([
        DeclareLaunchArgument("odom_topic", default_value="/aft_mapped_to_init"),
        DeclareLaunchArgument("odom_child_frame", default_value="body"),
        DeclareLaunchArgument("base_frame", default_value="base_link"),
        DeclareLaunchArgument("lidar_topic", default_value="/cloud_registered_body"),
        DeclareLaunchArgument("cloud_frame", default_value="body"),
        DeclareLaunchArgument("max_observation_age_s", default_value="0.40"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        Node(package="ros2_tools", executable="navigation_origin_node", parameters=[shared]),
        Node(
            package="ros2_tools",
            executable="local_obstacle_node",
            parameters=[shared, {
                "lidar_topic": LaunchConfiguration("lidar_topic"),
                "cloud_frame": LaunchConfiguration("cloud_frame"),
            }],
        ),
    ])
