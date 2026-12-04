"""Only the Nav2 servers required for a planner/controller experiment."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = LaunchConfiguration("params_file")
    servers = [
        Node(package="nav2_controller", executable="controller_server",
             name="controller_server", parameters=[params],
             remappings=[("cmd_vel", "cmd_vel_nav")]),
        Node(package="nav2_planner", executable="planner_server",
             name="planner_server", parameters=[params]),
        Node(package="nav2_bt_navigator", executable="bt_navigator",
             name="bt_navigator", parameters=[params]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_navigation",
             parameters=[{"autostart": True,
                          "node_names": ["controller_server", "planner_server", "bt_navigator"]}]),
    ]
    return LaunchDescription([DeclareLaunchArgument("params_file"), *servers])
