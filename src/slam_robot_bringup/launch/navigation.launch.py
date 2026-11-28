"""Drive on a saved map: the whole robot (base, IMU, EKF, lidar) plus Nav2 with AMCL localization.

    ros2 launch slam_robot_bringup navigation.launch.py map:=$HOME/maps/room1_run2.yaml
    (laptop) scripts/view_navigation.sh        # set the start pose, click goals, patrol a route

Start the robot where mapping started, facing the same way (AMCL's initial pose is the map origin);
otherwise set "2D Pose Estimate" in RViz. Keep the robot still for the first 3 s (IMU calibration).
robot:=false starts only Nav2 (when the robot stack already runs, or for bag replays).
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    here = FindPackageShare("slam_robot_bringup")
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([here, "launch", "robot.launch.py"])),
        launch_arguments={"use_mock": LaunchConfiguration("use_mock"),
                          "lidar": LaunchConfiguration("lidar"),
                          "imu": LaunchConfiguration("imu")}.items(),
        condition=IfCondition(LaunchConfiguration("robot")))
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("nav2_bringup"), "launch", "bringup_launch.py"])),
        launch_arguments={"map": LaunchConfiguration("map"),
                          "params_file": LaunchConfiguration("params_file"),
                          "use_sim_time": LaunchConfiguration("use_sim_time"),
                          "autostart": "true"}.items())
    # route of clicked points, driven in order or looped (laptop: Patrol window)
    patrol = Node(package="slam_robot_waypoints", executable="patrol", name="patrol", output="screen",
                  condition=IfCondition(LaunchConfiguration("patrol")))
    return LaunchDescription([
        DeclareLaunchArgument("map", default_value=os.path.expanduser("~/maps/room1_run2.yaml")),
        DeclareLaunchArgument("params_file",
                              default_value=PathJoinSubstitution([here, "config", "nav2.yaml"])),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("robot", default_value="true"),
        DeclareLaunchArgument("use_mock", default_value="false"),
        DeclareLaunchArgument("lidar", default_value="true"),
        DeclareLaunchArgument("imu", default_value="true"),
        DeclareLaunchArgument("patrol", default_value="true"),
        robot, nav2, patrol,
    ])
