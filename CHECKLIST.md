# slam-robot project checklist

Legend: `[x]` done and verified, `[~]` written and tested here but not yet proven on the robot or Pi, `[ ]` not started.
Last updated: 2026-11-18.

## 1. Pi and environment
- [x] Ubuntu Server 22.04 arm64 on the Pi 4B, headless, SSH works (`robot@slam.local`)
- [x] ROS 2 Humble installed natively (ros-base, slam_toolbox, nav2, robot_localization, rosbridge, laser_filters)
- [x] Docker build environment for Humble on the laptop (`docker/run.sh`)
- [x] Workspace pushed to private GitHub repo `itsJayMendoza/slam-robot`
- [x] Deploy key on the Pi, repo cloned at `~/slam-robot`, robot packages built natively
- [ ] `pip3 install pykrige==1.7.2` on the Pi
- [ ] Router: move 5 GHz off DFS channels (36-48), reserve the Pi's IP (MAC D8:3A:DD:1A:C2:C8)
- [ ] Decide: Pi regulatory domain (currently GB, intended PH)
- [ ] Laptop RViz against the Pi: `ros:humble` container with `--net=host`, `ROS_DOMAIN_ID=42` (laptop is Jazzy)
- [ ] Decide: move the Gazebo sim from Jazzy to Humble + Fortress, or keep it as a Jazzy sandbox
- [ ] Hold kernel upgrades once everything works (`apt-mark hold linux-image-raspi`)
- [ ] Always `sudo shutdown now` before cutting power (several hard cuts so far)

## 2. WiFi scanning (highest risk)
- [x] T3U Plus detected (USB 2357:0138), driver built via DKMS (morrownr/88x2bu-20210702), monitor mode works
- [x] Beacons received with sensible RSSI; adapter on the USB 2.0 side
- [x] Noise floor: radiotap has no noise field, so SNR is not measurable (noise_valid=false, SNR left empty)
- [x] Wireshark tools fail on this Pi (dumpcap permission error); scapy and tcpdump work instead
- [~] `slam_robot_wifi_scanner` (parser, outlier filter, averaging, channel hopper, action server, CLI): 18 tests pass
- [x] Scanner CLI run on the Pi with the real adapter: 8 APs found, Yumi 2.4G on channel 11, BSS Load present on all APs (strong routers report 0%)
- [x] Found: frames heard while tuned to another channel bias the mean low (up to 4 dB) and inflate std; on-channel filter fixes it but cuts samples about 5x
- [~] Adaptive hopping + on-channel filter default + low-confidence flag: written, 87 tests pass, action server verified with a fake adapter; not yet run on the Pi
- [x] Channels 12 and 13 are disabled by the T3U driver (the kernel lists them as `(disabled)`). Tried `rtw_country_code` PH and GB and `iw reg set GB`; none helped. The scanner covers channels 1-11, skips 12/13 and reports them as unavailable in each scan result
- [ ] Document the 1-11 limit; check once (phone app or another adapter) whether the surveyed building has any AP on channel 12 or 13
- [x] Hand-carried walk test (session 001, 5 spots, data and heatmap in `data/sessions/001`): `walk_survey` (guided stop-and-scan, writes records.json / waypoints.json / notification.json per the T1 format, one record per beacon, with encryption), `make_room_map` (room size -> map.yaml/.pgm); run on the Pi on 2026-11-13
- [ ] Repeatability: 3 back-to-back scans without moving anything; on-channel means should agree within a couple of dB
- [ ] Check which APs broadcast the BSS Load IE (channel utilization)
- [ ] Noise-floor test in several rooms (confirm the field is always absent)
- [~] Monitor-mode setup at boot (systemd unit; never touch `wlan0`): `scripts/setup_scanner_pi.sh` (also gives a python3 copy and `iw` only the capture capabilities, so the scanner runs in the ROS launch without root); not yet run on the Pi
- [ ] udev rule: no USB autosuspend for the T3U (and later the LiDAR and ESP32)
- [ ] Antenna mast at 0.7-1.2 m, USB 2.0 extension cable, antenna orientation fixed
- [ ] Optional: RTL-SDR as a separate noise-floor sensor
- [ ] Document noise floor and SNR as a limitation

## 3. Chassis, power, electronics
- [x] Assemble chassis, JGA25-360 motors, ball caster, second deck (3D-printed plates; one front caster)
- [x] Wiring per the plan, done on the robot: TB6612 PWMA/AIN1/AIN2 on GPIO 25/26/27, PWMB/BIN1/BIN2 on 14/17/13 (not 12), STBY on 33; encoders on 34/35 and 32/39 (blue VCC to 3.3 V); common ground. Motor labels: red M+, black M-, blue encoder VCC, green GND, yellow A, white B (the product description's colours are wrong)
- [x] MPU6050 on the Pi header (VCC pin 1, SDA pin 3, SCL pin 5, GND pin 6): wired and answering at 0x68 (chip is an MPU6500); mounted under the top plate on the robot's centre line
- [x] Encoders are clean quadrature (0 invalid steps, both wires equal edge counts); about 49,200 counts per wheel turn at 4x decoding (left wheel turned once by hand while reading the base firmware; the earlier figure of 5,000 was a misread one-turn test that really turned about 1/8 turn); 2 m floor test (firmware 0.4, 0.10 m/s, 20.6 s): 217,200 counts per metre, which matches 72 mm wheels at 49,100 counts per turn; left and right within 0.1%; right wheel turn count still to measure
- [x] Motor test (`firmware/src/motor_test`, 12 V bench supply, wheels in the air): left motor direction and right encoder sign are reversed (fix in firmware); speed rises evenly with duty, same both ways, left about 5-10% faster; wheels start at duty 8/255; speeds noted here in m/s were about 8x too high (wrong counts per turn), the motors are in line with the listed 201 rpm. A screw rubbing the left wheel was found and fixed
- [~] Floor test: 2 m straight at 0.10 m/s done over SSH (1.65 m measured, 217,200 counts per metre, firmware ran on 12 V supply); still to do: sideways drift, lowest controllable speed under load, gain tuning
- [ ] Power: 3S LiPo, DC-rated switch, inline fuse, XL4016 set to about 5.1 V, separate Pi rail
- [ ] Power ESP32 and LiDAR from the buck rail if the Pi's USB (about 1.2 A total) is too tight; test with all devices under load (so far ESP32, LiDAR and T3U all run from the Pi's USB through the mapping runs, robot still on the 12 V supply; recheck on battery)
- [ ] Measure battery runtime (Pi + LiDAR + motors); plan sessions for the long 0.5 m and 0.25 m surveys
- [ ] Mast stability, low ballast, doorway clearance of at least 80 cm
- [x] Measure track width on the built chassis (wheel radius 36 mm): 0.180 m tyre centre to tyre centre (21.5 cm outside, 3.5 cm tyres); the lidar spin test gives an effective 0.175 m (`wheel_separation_multiplier: 0.973`)

## 4. ESP32 firmware and base bridge
- [~] Firmware `firmware/src/base`: 11-bit PWM at 20 kHz, direction fixes (both wheels confirmed forward), encoders on the pulse-counter hardware, wheel-speed PI with feedforward, 0.23 m/s limit (50,000 counts/s; was 7,000 counts/s, only about 4 cm/s, before the rescale), 500 ms command timeout (verified), stall / wrong-direction / overspeed faults (overspeed verified when a sign error made a wheel run away); 0.5: stall only near full duty (450 of 500 for 1.5 s) and a larger integral limit (300), after 0.4's threshold (250 for 1 s) stopped the left wheel for 86 s on the floor during a survey while nothing blocked it; the ROS driver now retries 2 s after any fault instead of waiting for zero commands; bench-tested in the air: holds 5,000 counts/s within ±200, jerky below about 2,000 counts/s (wheels at the start-up threshold); gains to tune on the floor
- [x] USB serial protocol: ASCII lines, `v <l> <r>` in counts/s answered by encoder counts, speeds and fault bits (documented in `firmware/src/base/main.cpp`)
- [x] Base on the Pi: ros2_control hardware interface + `diff_drive_controller` (as in andino and bumperbot) giving `/odom`, `/cmd_vel`, TF odom to base_link. `slam_robot_hardware` (C++ SystemInterface, firmware protocol, 5 gtests) and `slam_robot_bringup` (`base.launch.py`, `controllers.yaml`: separation 0.180 m, radius 0.036 m, 0.20 m/s and 1.5 rad/s limits) written; verified with mock hardware in Docker (controllers active, /odom and TF move with /cmd_vel); runs on the robot: connects to firmware 0.4, both controllers active, teleop_twist_keyboard over SSH drives every direction correctly (wheels in the air); on the floor through ROS: teleop drove both mapping runs
- [x] `slam_robot_imu`: MPU6050 on the Pi's I2C bus, `imu/data_raw` (gyro + accel, covariances from a stationary calibration, `~/calibrate` service for re-measuring the bias at a waypoint), `imu_check` CLI; 21 tests pass; bench-tested on the Pi: 100 Hz, gyro z noise about 0.12 deg/s, stable bias. On the robot: +90 for a 90-degree left turn, 95 Hz in `robot.launch.py`, `gyro_z_scale: 0.980` from the lidar spin test
- [~] `slam_robot_base`: serial link + `base_drive` (status, `straight` with counts-per-metre calibration and straight-line hold, keyboard `teleop`) for floor tests over SSH; 12 tests pass; drove 2 m on the floor over SSH from the Pi; keyboard teleop on the floor works (forward, reverse, turns on the spot)
- [~] Teleop through ROS (`/cmd_vel`): works from an SSH session on the Pi; from the laptop over `ROS_DOMAIN_ID=42` still to try

## 5. LiDAR, fusion, mapping
- [x] YDLidar-SDK and `ydlidar_ros2_driver` on the Pi (`scripts/setup_ydlidar_pi.sh`; `lidar.launch.py`; X3 on /dev/ydlidar, 115200 baud, `isSingleChannel: true`, /scan about 6.5 Hz, 620 points, even coverage over 360 degrees)
- [~] Verify X3 minimum range, blind spot, glass and dark-surface behavior: scan-plane check done (T3U antenna folded below the scan plane; it had blanked 15-20 and 40-50 deg). A fixed blind slice remains at about -157 deg (back right, 70-80% invalid in two robot orientations), probably a screw head next to the lidar; it gives invalid readings, not false points, so it is left unmasked. Corners, openings and far clutter cause the other invalid sectors. Glass and dark surfaces still to check
- [ ] Mask the mast angular slice (`ignore_array` or laser_filters)
- [~] URDF and TF tree for the real robot (`slam_robot_description`): the 3D-printed chassis meshes from the reference repo (Apache-2.0, credited in meshes/README.md) with 72 mm wheels 0.180 m apart on the motor mounts, the front caster only, IMU at the chassis mount, lidar 40 mm ahead of the axle at the chassis mount height; X3 direction verified by the box test (box 50 cm ahead at 0 deg / 0.53 m, on the left at +90 deg), so `laser_yaw` stays 0
- [~] EKF (`robot_localization`) fusing odometry and IMU: `ekf.yaml` (wheel vx/vy/yaw rate + gyro yaw rate, 2D) and `robot.launch.py` (base + IMU + lidar + EKF; diff_drive_controller leaves the odom TF to the EKF). Docker test with mock wheels and a fake gyro: EKF follows a 0.1 m/s, 0.5 rad/s arc (yaw 119 deg vs 115 commanded), only the EKF publishes odom -> base_footprint. imu_node now publishes reliable QoS so robot_localization receives it. Runs on the robot (`robot.launch.py`: IMU 95 Hz, /odom 49 Hz, EKF 29 Hz, /scan; still-standing heading creep about 2 deg/min). Spin test with the lidar as reference (start/end scans matched): one turn left was 366.5 deg, right 370.0 deg; wheels counted 2.7-2.8% short both ways, so `wheel_separation_multiplier: 0.973`; gyro read 1-4% high, about 2% after separating bias and scale, so `gyro_z_scale: 0.980`. Check spin after the corrections (left, true 363.5 deg from the lidar): wheels 363.3, gyro 364.4, EKF 364.4, all within 0.3%
- [x] `slam_toolbox` mapping run, map saved: `slam.yaml` (5 cm cells, 8 m range, a scan every 15 cm or 8.6 deg), `mapping.launch.py`, laptop viewer `scripts/view_mapping.sh` + `rviz/mapping.rviz`. Docker test with a simulated 5 x 3.5 m room and a 0.4 m box: walls within 1 cm, box found, robot pose on the map within 1 cm of the truth, map saved with map_saver_cli. Real room on the robot: the first run (fast turns while driving) gave doubled, rotated walls; the second run (0.1 m/s, turns on the spot at 0.3 rad/s, never driving and turning together) gave straight 5-10 cm walls and square corners in the main room (about 3.2 x 2.55 m in the map), with some speckle in a narrow side area. Sensor recording of that run kept for offline tuning. Not yet measured against tape for E1. Save maps with `map_saver_cli ... --free 0.196`: Humble's default 0.25 makes the unknown space it writes (205) load back as free floor in Nav2 and in our tools (found on room1_run2: 25,480 unknown cells read as free; the loader now warns)
- [ ] Experiment 1 targets: wall RMSE at most 0.10 m, overlap at least 85%
- [ ] Document that the X3 is the LiDAR used (the thesis text names the LD06)

## 6. Navigation
- [~] Nav2 tuned for a small differential robot at low speed: `nav2.yaml` (Regulated Pure Pursuit at 0.10 m/s, turns on the spot at 0.4 rad/s so the lidar keeps up, NavFn planner, 0.16 x 0.22 m footprint, 0.25 m inflation, 10 cm / 14 deg goal tolerance), `navigation.launch.py` (robot + nav2_bringup), laptop viewer `scripts/view_navigation.sh` + `rviz/navigation.rviz` (2D Pose Estimate, 2D Goal Pose). Docker test on the room1_run2 map with the mock base and a lidar simulated from the map: goal in the main room reached (7 cm from the goal), return to start reached; a goal past the cluster of small obstacles (likely chair or table legs) in the side area was refused as blocked (15 cm gaps). Patrol: `patrol` node (slam_robot_waypoints, started by `navigation.launch.py`) drives points clicked in RViz (Publish Point) in order or in a loop, controlled from a laptop Patrol window (Start / Stop / Undo / Clear / Loop) over plain std_msgs so the Jazzy laptop works with the Humble robot; route saved to `~/maps/patrol_route.yaml`. Docker test: 3 points, 2 full loops, stop, resume, then finished with loop off, no point missed. Tight spaces: exact footprint, no padding, 2.5 cm costmaps, steep inflation; Docker test through a wall gap: 35 cm passes 3 of 3 (3-4 cm to spare each side), 30 cm 2 of 3; 40 cm was the limit before. On the robot: goals and multi-point patrol with Loop work from the laptop (2026-11-28); tight-gap test on the robot still to do
- [~] Localization on the saved map: AMCL (likelihood field, initial pose = where mapping started). Replay of the second mapping run's recording against its map: AMCL vs slam_toolbox median 3 cm, 95% 12 cm, max 15 cm; heading median 1.5 deg, max 10 deg (during turns). In the simulated drive AMCL stayed within 4-5 cm of the true pose. On the robot: localizes on room1_run2 from the start mark and holds during patrols
- [ ] Reliable goal reaching; stop and settle behavior

## 7. Survey logic
- [~] `slam_robot_waypoints` (lattice, clearance, connectivity, lawnmower, JSON/CSV, map loader, CLI): 23 tests pass
- [~] `slam_robot_interfaces` (ScanAtWaypoint action, ApReading, RawReading)
- [~] `slam_robot_survey_manager`: state machine (IDLE, NAVIGATING, SETTLING, SCANNING, PAUSED, DONE), NavigateToPose per waypoint, settle check (odometry still for 1 s, 8 s timeout), ScanAtWaypoint call, retry once then inaccessible, Pause / Resume / Stop, Skip / Restore a point (kept apart from inaccessible), scans anyway when Nav2 gives up within 25 cm of a point (real pose logged), sessions named survey_001, survey_002, ... automatically; points from `generate_waypoints` on the saved map (start = map origin, so the same map and spacing give the same points) or a saved waypoint file; `survey.launch.py` (navigation + scanner + manager), laptop `scripts/view_survey.sh` (RViz + Survey window: spacing, dwell, skip / restore, Plan / Start / Pause / Resume / Stop); 10 tests. Docker test with the mock base, map-raycast lidar and a stand-in scanner: 14 points at 0.5 m on room1_run2, pause and resume mid-way, all scanned, 248 s, stops within 11 cm of the plan; `postprocess` read the session unchanged (off-channel frames removed, IDW for every network). Still to do on the robot
- [~] Run folder: the walk-survey session format (`records.json` one record per beacon with the localized pose, `waypoints.json`, `notification.json`), plus `survey_meta.json` (settings, per-stop status, attempts, actual pose, notes, completion time), `plan/` (waypoints.json/.csv to repeat the run) and `map/`; per-waypoint averages come from `postprocess` (merged.json) instead of a separate `waypoint_avg.csv`
- [x] `/survey/status` (state, point N of total, scanned / inaccessible counts, scan progress, ETA, last stop's strongest network) and `/survey/markers` (stops coloured by status)
- [x] Total survey completion time recorded per run (`survey_meta.json` `completion_time_s`: first arrival to last scan)
- [~] Repeat-run support: `survey.launch.py waypoints:=~/sessions/<old>/plan/waypoints.json`, or the same map + spacing (deterministic)
- [x] Test the manager with a mock scanner and mock Nav2 before the real robot (Docker, see above)

## 8. Post-processing
- [~] `slam_robot_interpolation` (IDW, Ordinary Kriging, variance, holdout, k-fold, thinning, metrics, per-AP table, gap finder): 34 tests pass
- [~] Heatmap PNG rendering overlaid on the floor plan (RSSI, SNR where valid, noise where valid, Kriging variance): `heatmap_preview` (IDW, one network + all networks, extrapolated cells hatched), cropped to the floor around the measured spots with readable labels, `--method IDW|Kriging` (analyze.sh saves both); first Kriging on real data: survey_003 (0.25 m, 30 points) ran for 5 networks, IDW and Kriging within 0.3-2 dB on average; Kriging variance panel still to do
- [~] `slam_robot_postprocess`: the T1 post-processing pipeline, phases A-D (session checks, untouched raw copy, cleaning with per-reason counts incl. off-channel and the adapter's -239 placeholder, median merge, per-SSID sets, grid from map.yaml, IDW, Kriging with min-points/fail handling, all-networks view, T1 JSON outputs); 26 tests incl. the T1 worked example reproduced exactly; run on the first real walk (session 001). Not yet: HTTP transfer + 3-attempt retry
- [ ] Coverage gap report as a deliverable (document or CSV), with measured vs interpolated
- [ ] Threshold values configurable (RSSI -67 dBm, SNR 20 dB; the thesis lit review's 25 dB noted)
- [x] Run on real data: two robot surveys of room1 (10 points, 0.5 m, 5 s): 528 / 514 records, 319 / 273 accepted (off-channel the main rejection), IDW for 6 networks; Kriging skipped (needs 20 points)
- [x] `experiments` CLI (E2 `dwell`, E3 `repeat`, E4 `compare`) on the postprocess cleaning, waypoints matched by ID; 3 tests. First numbers from the two robot runs: E3 across-run std mean 2.6 dB, 65% of pairs within 3 dB; E2 within-dwell std (5 s) mean 1.4-1.8 dB

## 9. Web interface
- [ ] rosbridge and a Flask or FastAPI backend
- [ ] Configuration tab (dwell 5/10/15 s, spacing, run label, start/stop)
- [ ] Live Monitoring tab (robot on floor plan, waypoint N of total, live RSSI, ETA)
- [ ] Results tab (heatmaps, IDW/Kriging toggle, variance map, CSV and PNG export)
- [ ] Usable by a non-technical person (SUS evaluation)

## 10. Experiments
- [ ] E1 SLAM mapping fidelity
- [ ] E2 Dwell time 5/10/15 s (std at most 3 dBm)
- [ ] E3 Repeatability, 5 runs, same waypoints (std at most 3 dBm)
- [ ] E4 Robot vs walk test (RMSE at most 6 dBm)
- [ ] E5 Sampling interval 0.5/1.0/1.5/2.0 m plus the 0.25 m ground truth (RMSE at most 3.5 dBm)
- [ ] E6 Inaccessible zones, thinning 100/75/50/25% (boundary error at most 4 dBm)
- [ ] E7 Interpolation performance, 20-25% holdout, IDW vs Kriging
- [ ] E8 Usability

## 11. Repo hygiene
- [x] Commit the Dockerfile change, `slam_robot_interpolation` and this checklist
- [ ] README: robot packages, build steps, Pi setup notes
