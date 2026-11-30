# Development notes

## Workspace layout

- Laptop simulation (ROS 2 Jazzy + Gazebo Harmonic): `diffbot_description`, `diffbot_bringup`.
- Robot packages (ROS 2 Humble, Raspberry Pi 4B): every `slam_robot_*` package. The laptop is not
  Humble, so they are built and tested in Docker (`build_humble/`, `install_humble/`).

## Simulation (Jazzy, native)

    colcon build --symlink-install && source install/setup.bash
    ros2 launch diffbot_bringup slam_sim.launch.py
    ros2 run teleop_twist_keyboard teleop_twist_keyboard

## Robot packages in Docker (Humble)

    docker/run.sh "colcon build --build-base build_humble --install-base install_humble \
        --packages-select slam_robot_interfaces slam_robot_wifi_scanner slam_robot_waypoints \
        slam_robot_interpolation slam_robot_postprocess slam_robot_imu slam_robot_base \
        slam_robot_description slam_robot_hardware slam_robot_survey_manager slam_robot_bringup"
    docker/run.sh "python3 -m pytest -q src/slam_robot_wifi_scanner/test"

## On the Pi

    cd ~/slam-robot && git pull
    colcon build --packages-select <the robot packages>

The lidar driver is a separate overlay built once with `scripts/setup_ydlidar_pi.sh`; the WiFi
scanner's capture permissions come from `scripts/setup_scanner_pi.sh` (run once, after a build).

## ESP32 base firmware

    cd firmware && ~/.platformio/penv/bin/pio run -e base -t upload      # from the laptop
    cd firmware && ~/.local/bin/pio run -e base -t upload --upload-port /dev/esp32   # from the Pi

Status, experiments and open items: `CHECKLIST.md`.
