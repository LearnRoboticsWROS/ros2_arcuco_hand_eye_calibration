# Copyright 2026 Learn Robotics with ROS
# Licensed under the Apache License, Version 2.0
"""Example calibration launch for a Universal Robots UR5 + Intel RealSense.

This is meant as a template. Edit the parameters at the top of the file to
match your robot brand, camera model, marker size, and tool offset.

Assumes the robot driver and the camera driver are ALREADY running in
separate terminals — this launch only spawns the calibration node and a
robot_state_publisher fed by a sample URDF (replace with your own).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ------------------------------------------------------------------ args
    declared = [
        DeclareLaunchArgument("marker_size",  default_value="0.090",
                              description="ArUco marker side in meters"),
        DeclareLaunchArgument("marker_id",    default_value="0",
                              description="ArUco marker ID"),
        DeclareLaunchArgument("aruco_dict",   default_value="DICT_4X4_50"),
        DeclareLaunchArgument("tool_z_offset", default_value="0.190",
                              description="Flange → tool-tip distance (m)"),
        DeclareLaunchArgument("num_samples",  default_value="50"),
        DeclareLaunchArgument("flange_link",  default_value="tool0",
                              description="UR convention — change for your robot"),
        DeclareLaunchArgument("base_link",    default_value="base_link"),
        DeclareLaunchArgument("camera_info_topic",
                              default_value="/camera/color/camera_info"),
        DeclareLaunchArgument("camera_image_topic",
                              default_value="/camera/color/image_raw"),
        DeclareLaunchArgument("camera_optical_frame",
                              default_value="camera_color_optical_frame"),
        DeclareLaunchArgument("camera_link",  default_value="camera_link"),
    ]

    calibration_node = Node(
        package="ros2_aruco_hand_eye_calibration",
        executable="aruco_calibration_node",
        name="aruco_calibration_node",
        output="screen",
        emulate_tty=True,
        parameters=[{
            "marker_size":          LaunchConfiguration("marker_size"),
            "marker_id":            LaunchConfiguration("marker_id"),
            "aruco_dict":           LaunchConfiguration("aruco_dict"),
            "tool_z_offset":        LaunchConfiguration("tool_z_offset"),
            "num_samples":          LaunchConfiguration("num_samples"),
            "flange_link":          LaunchConfiguration("flange_link"),
            "base_link":            LaunchConfiguration("base_link"),
            "camera_info_topic":    LaunchConfiguration("camera_info_topic"),
            "camera_image_topic":   LaunchConfiguration("camera_image_topic"),
            "camera_optical_frame": LaunchConfiguration("camera_optical_frame"),
            "camera_link":          LaunchConfiguration("camera_link"),
        }],
    )

    return LaunchDescription(declared + [calibration_node])
