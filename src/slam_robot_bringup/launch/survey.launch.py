"""WiFi survey on a saved map: navigation (robot + Nav2 + AMCL) + WiFi scanner + survey manager.

    ros2 launch slam_robot_bringup survey.launch.py map:=$HOME/maps/room1_run2.yaml
    (laptop) scripts/view_survey.sh        # Plan / Start / Pause / Stop, spacing, dwell, progress

Stop-and-scan: each waypoint is driven to, the robot settles, the T3U scans for the dwell time.
Sessions go to ~/sessions/<label>. One-time Pi setup for the scanner: scripts/setup_scanner_pi.sh
(capture permissions without running ROS as root; T3U in monitor mode at boot).
scanner:=false leaves the scanner out (when testing with a stand-in scanner).
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    here = FindPackageShare("slam_robot_bringup")
    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([here, "launch", "navigation.launch.py"])),
        launch_arguments={"map": LaunchConfiguration("map"), "patrol": "false",
                          "use_mock": LaunchConfiguration("use_mock"),
                          "lidar": LaunchConfiguration("lidar"),
                          "imu": LaunchConfiguration("imu")}.items())
    scanner = Node(
        package="slam_robot_wifi_scanner", executable="scanner_node", name="wifi_scanner",
        output="screen",
        # a python3 copy holding only the capture capabilities (setup_scanner_pi.sh)
        prefix=LaunchConfiguration("scanner_python"),
        parameters=[PathJoinSubstitution(
            [FindPackageShare("slam_robot_wifi_scanner"), "config", "scanner.yaml"])],
        condition=IfCondition(LaunchConfiguration("scanner")))
    manager = Node(
        package="slam_robot_survey_manager", executable="survey_manager", name="survey_manager",
        output="screen",
        # typed explicitly: "floor:=1" or "spacing:=1" would otherwise arrive as integers
        parameters=[{"map_yaml": LaunchConfiguration("map"),
                     "spacing": ParameterValue(LaunchConfiguration("spacing"), value_type=float),
                     "dwell_s": ParameterValue(LaunchConfiguration("dwell"), value_type=float),
                     "floor": ParameterValue(LaunchConfiguration("floor"), value_type=str),
                     "waypoints_file": ParameterValue(LaunchConfiguration("waypoints"), value_type=str)}])
    return LaunchDescription([
        DeclareLaunchArgument("map", default_value=os.path.expanduser("~/maps/room1_run2.yaml")),
        DeclareLaunchArgument("spacing", default_value="1.0"),
        DeclareLaunchArgument("dwell", default_value="10.0"),
        DeclareLaunchArgument("floor", default_value="1"),
        DeclareLaunchArgument("waypoints", default_value="",
                              description="reuse a waypoint set, e.g. ~/sessions/<old>/plan/waypoints.json"),
        DeclareLaunchArgument("scanner", default_value="true"),
        DeclareLaunchArgument("scanner_python", default_value="/usr/local/bin/python3-netcap"),
        DeclareLaunchArgument("use_mock", default_value="false"),
        DeclareLaunchArgument("lidar", default_value="true"),
        DeclareLaunchArgument("imu", default_value="true"),
        nav, scanner, manager,
    ])
