"""Composite CBF safety filter on UniPilot for ANYmal (velocity mode).

    art_planner -> path_follower_forward --cmd--> composite_cbf --safe cmd--> ANYmal

Topic arguments left empty are not remapped. By default the safe command is only published on
/composite_cbf/safe_cmd_twist(_stamped), i.e. the launch runs in shadow mode until cmd_out_topic is set.

    ros2 launch composite_cbf anymal.launch.py cmd_in_topic:=<path follower twist> cmd_out_topic:=<anymal twist>
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


ARGS = {
    # name: (default, remapped node topic, description)
    "obstacles_topic": ("/cbf_pc_selector/output_pc", "~/obstacles", "sparsified cloud in frame_body (PointCloud2)"),
    "odom_topic": ("", "~/odom", "UniPilot odometry (nav_msgs/Odometry), twist transformed to frame_body via TF"),
    "cmd_in_topic": ("", "~/cmd_in", "nominal command from the path follower (geometry_msgs/Twist)"),
    "cmd_in_stamped_topic": ("", "~/cmd_in_stamped", "nominal command (geometry_msgs/TwistStamped)"),
    "cmd_out_topic": ("", "~/safe_cmd_twist", "safe command to ANYmal (geometry_msgs/Twist)"),
    "cmd_out_stamped_topic": ("", "~/safe_cmd_twist_stamped", "safe command to ANYmal (geometry_msgs/TwistStamped)"),
}


def launch_setup(context):
    remappings = []
    for name, (_, node_topic, _) in ARGS.items():
        topic = LaunchConfiguration(name).perform(context)
        if topic:
            remappings.append((node_topic, topic))
    return [
        Node(
            package="composite_cbf",
            executable="composite_cbf_node",
            name="composite_cbf",
            parameters=[LaunchConfiguration("config").perform(context)],
            remappings=remappings,
            output="screen",
        )
    ]


def generate_launch_description():
    default_cfg = os.path.join(get_package_share_directory("composite_cbf"), "config", "anymal.yaml")
    return LaunchDescription(
        [DeclareLaunchArgument("config", default_value=default_cfg, description="parameter file")]
        + [DeclareLaunchArgument(n, default_value=d, description=desc) for n, (d, _, desc) in ARGS.items()]
        + [OpaqueFunction(function=launch_setup)]
    )
