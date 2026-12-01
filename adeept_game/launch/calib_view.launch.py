"""RViz view of the real arm while calibrating / testing joints one at a time.

  ros2 launch adeept_game calib_view.launch.py

Run it NEXT TO a running serial_bridge. With only some joints enabled,
/joint_states lacks the others and robot_state_publisher cannot place the arm,
so joint_state_publisher (in the /viz namespace) merges the bridge's joints
with 0 rad for the rest and publishes /viz/joint_states. Nothing here publishes
/joint_states or /arm/joint_command, so it never interferes with the bridge.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    urdf_share = get_package_share_directory("adeept_urdf")
    urdf_file = os.path.join(urdf_share, "urdf", "AdeeptURDF.SLDASM.urdf")
    with open(urdf_file) as f:
        robot_description = f.read()

    return LaunchDescription([
        Node(package="joint_state_publisher", executable="joint_state_publisher",
             namespace="viz", arguments=[urdf_file],
             parameters=[{"source_list": ["/joint_states"], "rate": 20}]),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}],
             remappings=[("joint_states", "/viz/joint_states")]),
        Node(package="rviz2", executable="rviz2", output="log",
             arguments=["-d", os.path.join(urdf_share, "rviz", "display.rviz")]),
    ])
