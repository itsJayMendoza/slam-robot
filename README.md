# slam-robot: WiFi survey robot

The robot drives around a floor by itself, measures WiFi signal strength at evenly spaced points,
and the laptop turns the measurements into coverage heatmaps.

You use it in three steps:

1. **Map** the area once (you drive the robot with the keyboard).
2. **Survey** it (the robot drives to each point and scans WiFi by itself).
3. **Get the results** on the laptop (heatmaps and numbers).

---

## 1. Set up the laptop (once)

You need a laptop with **Ubuntu 24.04**, on the same WiFi network as the robot.

Open a terminal (Ctrl+Alt+T) and run these blocks one at a time.

**Basic tools:**

    sudo apt update
    sudo apt install -y git curl nmap python3-tk python3-matplotlib python3-numpy python3-scipy python3-yaml docker.io
    sudo usermod -aG docker $USER

Log out and back in once (so Docker works without `sudo`).

**ROS 2 Jazzy** (the map viewer and the robot's control windows):

    sudo apt install -y software-properties-common
    sudo add-apt-repository -y universe
    export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
    curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
    sudo dpkg -i /tmp/ros2-apt-source.deb
    sudo apt update && sudo apt install -y ros-jazzy-desktop

**This project:**

    git clone https://github.com/itsJayMendoza/slam-robot.git ~/slam-robot

All laptop commands below are run from that folder: `cd ~/slam-robot`.

---

## 2. Connect to the robot

1. Turn the robot on and wait about **1 minute**.
2. Find it on the network:

       ping -c 2 slam.local

   If it answers, use `slam.local` as the robot's address. If not, search the network with nmap.
   First find your network range (the number after `src`, e.g. `192.168.1.25` means
   `192.168.1.0/24`):

       ip route | grep default

   Then list the devices on it:

       sudo nmap -sn 192.168.1.0/24

   The robot is the entry showing **MAC Address D8:3A:DD:1A:C2:C8 (Raspberry Pi Trading)**.
   The line just above it shows its IP address. Use that IP instead of `slam.local` below.

3. Log in:

       ssh robot@slam.local

   (Password: given with the robot.) You are now typing **on the robot**. Type `exit` to leave.

**Tip:** most tasks need two or three terminals logged in to the robot at once. Open a new terminal
window (Ctrl+Alt+T) and run `ssh robot@slam.local` in each.

### The robot on a new WiFi network

The robot joins the WiFi network it was set up with. To change it, connect the robot to your router
with a network cable, find it with nmap as above, log in, and edit the WiFi name and password:

    sudo nano /etc/netplan/50-cloud-init.yaml
    sudo netplan apply

---

## 3. Make a map (once per area)

Clear the floor of loose cables and small objects. Put the robot where you want it to **start**,
and mark that spot on the floor with tape (the robot must start from here, facing the same way,
for every survey on this map).

**Robot terminal 1**, start mapping (don't touch the robot for 3 seconds):

    ros2 launch slam_robot_bringup mapping.launch.py

**Laptop**, watch the map grow:

    cd ~/slam-robot && scripts/view_mapping.sh

**Robot terminal 2**, drive with the keyboard:

    ros2 run teleop_twist_keyboard teleop_twist_keyboard

- Press **x** about 15 times (speed about 0.10) and **c** about 11 times (turn about 0.30).
- **i** forward, **j** / **l** turn on the spot, **k** stop.
- Drive slowly along the walls. **Never drive and turn at the same time**: stop, turn, stop,
  drive. Finish back on the tape mark, facing the start direction.

**Save the map** (in terminal 2, after Ctrl+C), giving it a name, e.g. `office`:

    mkdir -p ~/maps
    ros2 run nav2_map_server map_saver_cli -f ~/maps/office --free 0.196

Then stop the mapping in terminal 1 (see [Stopping](#6-stopping)).

---

## 4. Run a WiFi survey

1. Put the robot on the **tape mark, facing the start direction**.
2. **Robot terminal**, start the survey (use your map's name):

       ros2 launch slam_robot_bringup survey.launch.py map:=$HOME/maps/office.yaml

   Wait until it prints `ready: press Plan to place the survey points` (up to 30 seconds).
3. **Laptop:**

       cd ~/slam-robot && scripts/view_survey.sh

   Two windows open: the map (RViz) and the **WiFi survey** window.
4. Check the **red dots** (what the robot sees) sit on the map's black walls. If they don't, click
   **2D Pose Estimate** in RViz, then click where the robot really is and drag in the direction it
   faces.
5. In the WiFi survey window:
   - **Spacing**: distance between points (0.5 m = detailed, 1.0 m = faster).
   - **Dwell**: seconds of WiFi scanning at each point (5, 10 or 15).
   - Press **Plan**. Grey dots with numbers appear on the map.
   - To leave a point out, type its number and press **Skip** (**Restore** brings it back).
   - Press **Start**.

The dots turn **green** (now), **blue** (scanned), **red** (could not reach), **black** (skipped).
**Pause**, **Resume** and **Stop** work at any time. The window shows progress and time left.
When it says `survey finished`, the data is saved on the robot as `survey_001`, `survey_002`, ...

---

## 5. Get the results (laptop)

Copy the survey from the robot and make the heatmap (use the survey's name):

    cd ~/slam-robot
    scripts/analyze.sh fetch survey_001
    scripts/analyze.sh process runs/survey_001

If the robot is reached by IP instead of `slam.local`, put it in front:
`ROBOT=robot@192.168.1.42 scripts/analyze.sh fetch survey_001`.

The heatmap pictures are saved in `runs/survey_001/`: one for IDW and, when the survey has at least
20 points (e.g. spacing 0.25 m), one for Kriging. For a specific network:

    scripts/analyze.sh process runs/survey_001 "Network Name"

Compare repeated surveys of the same points:

    scripts/analyze.sh repeat runs/survey_001 runs/survey_002

The first `analyze.sh` run takes about 10 minutes (it prepares its tools once).

To list the surveys stored on the robot: `ssh robot@slam.local ls ~/sessions`

---

## 6. Stopping

- In the terminal running `ros2 launch`, press **Ctrl+C once** and **wait** for the prompt to come
  back (up to 20 seconds). Pressing it again does not speed it up.
- Close RViz on the laptop (the small windows close with it).
- Check nothing is left running on the robot:

      pgrep -a -f "ydlidar|component_container|ros2_control_node|survey_manager|scanner_node|slam_toolbox"

  If it lists anything, stop it with the number at the start of the line:

      kill 1234

  and if it is still there, `kill -9 1234`.

**Turning the robot off:** always shut down first, then switch off the power when the green light
stops blinking:

    sudo shutdown now

---

## 7. Good to know

- **The robot cannot see drops.** Never use it near stairs, ledges or table edges.
- **Low objects are invisible** to it (lower than about 16 cm: thresholds, bags, cables). Clear the
  floor before mapping and surveying.
- **Don't swap the USB cables** on the robot: each device has its own port.
- If the robot **sits still for long** at a point, it is retrying; after a while it marks the point
  red and moves on.
- **"Lidar timed out" / no red dots:** unplug the lidar's USB cable from the robot, wait 5 seconds,
  plug it back into the same port, and start again.
- If the startup shows `fixed points 420` (not about 620), stop and start again.
- After an update from GitHub: on the robot
  `cd ~/slam-robot && git pull && colcon build --packages-up-to slam_robot_bringup`, and on the
  laptop `cd ~/slam-robot && git pull`.

Developer notes: [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md). Project status: [CHECKLIST.md](CHECKLIST.md).
