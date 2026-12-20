from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare("auv_turtle_artist")
    default_params = PathJoinSubstitution([pkg_share, "config", "params.yaml"])

    linear_speed_arg = DeclareLaunchArgument(
        "linear_speed",
        default_value="2.0",
        description="Default forward linear speed for turtle1",
    )

    linear_speed = LaunchConfiguration("linear_speed")

    turtlesim_node = Node(
        package="turtlesim",
        executable="turtlesim_node",
        name="turtlesim",
        output="screen",
    )

    shape_server_node = Node(
        package="auv_turtle_artist",
        executable="shape_server.py",
        name="shape_server",
        output="screen",
        parameters=[
            default_params,
            {"linear_speed": linear_speed},
        ],
    )

    stats_node = Node(
        package="auv_turtle_artist",
        executable="stats_node.py",
        name="stats_node",
        output="screen",
        parameters=[default_params],
    )

    tf_broadcaster_node = Node(
        package="auv_turtle_artist",
        executable="tf_broadcaster.py",
        name="tf_broadcaster",
        output="screen",
        parameters=[default_params],
    )

    tf_follower_node = Node(
        package="auv_turtle_artist",
        executable="tf_follower.py",
        name="tf_follower",
        output="screen",
        parameters=[default_params],
    )

    return LaunchDescription([
        linear_speed_arg,
        turtlesim_node,
        shape_server_node,
        stats_node,
        tf_broadcaster_node,
        tf_follower_node,
    ])