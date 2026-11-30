#!/usr/bin/env bash
# Build the YDLidar SDK and ydlidar_ros2_driver on the Pi (native Humble) into ~/ydlidar_ws.
# The upstream driver uses the Foxy-style declare_parameter("name") call, which does not compile on
# Humble, so the declares are patched to pass the variable's default. No sudo: the SDK installs
# to ~/ydlidar_ws/sdk_install. Use the result with: source ~/ydlidar_ws/install/setup.bash
# The SDK is also patched to warn about "Real points N > fixed points M" only when the sweep is more
# than 5% longer than the size measured at start-up: the X3 normally runs 1% over (626-629 against
# 620), which printed a warning every sweep, while a bad start-up measurement (420) still warns.
# Safe to re-run: the patches are idempotent and the driver is rebuilt against the patched SDK.
set -euo pipefail
WS="$HOME/ydlidar_ws"
mkdir -p "$WS/src"; cd "$WS"
[ -d YDLidar-SDK ] || git clone --depth 1 https://github.com/YDLIDAR/YDLidar-SDK.git
[ -d src/ydlidar_ros2_driver ] || git clone --depth 1 https://github.com/YDLIDAR/ydlidar_ros2_driver.git src/ydlidar_ros2_driver
python3 - <<PY
p="$WS/YDLidar-SDK/src/CYdLidar.cpp"
s=open(p).read()
old='''        warn("[YDLIDAR]: Real points %lu > fixed points %d", count, all_node_count);'''
new='''        if (count > all_node_count + all_node_count / 20)  // slam-robot: only a real mismatch
          warn("[YDLIDAR]: Real points %lu > fixed points %d", count, all_node_count);'''
if "slam-robot: only a real mismatch" not in s:
    assert old in s, "SDK changed: warning line not found"
    open(p, "w").write(s.replace(old, new))
PY
mkdir -p YDLidar-SDK/build && (cd YDLidar-SDK/build && cmake -Wno-dev -DCMAKE_INSTALL_PREFIX="$WS/sdk_install" .. >/dev/null && make -j3 && make install)
python3 - <<PY
import re
p="$WS/src/ydlidar_ros2_driver/src/ydlidar_ros2_driver_node.cpp"
L=open(p).read().split("\n")
for i,l in enumerate(L):
    m=re.match(r'(\s*)node->declare_parameter\("(\w+)"\);',l)
    if m:
        g=re.search(r'get_parameter\("%s",\s*(\w+)\)'%m.group(2),L[i+1]); assert g,(i,L[i+1])
        L[i]='%snode->declare_parameter("%s", %s);'%(m.group(1),m.group(2),g.group(1))
open(p,"w").write("\n".join(L))
PY
source /opt/ros/humble/setup.bash
# Clean rebuild: colcon also builds its own copy of the SDK (ydlidar_sdk) from YDLidar-SDK/, and an
# incremental build left the driver linked to the old, unpatched copy.
rm -rf build/ydlidar_sdk install/ydlidar_sdk build/ydlidar_ros2_driver install/ydlidar_ros2_driver
CMAKE_PREFIX_PATH="$WS/sdk_install" colcon build --symlink-install \
  --cmake-args -DCMAKE_EXE_LINKER_FLAGS="-L$WS/sdk_install/lib"
