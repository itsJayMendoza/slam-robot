#!/usr/bin/env bash
# One-time Pi setup so the WiFi scanner runs inside the normal ROS launch (survey.launch.py) without
# running ROS as root:
#   1. /usr/local/bin/python3-netcap: a copy of python3 holding only the capture capabilities
#      (raw sockets for scapy, network admin for channel hopping); survey.launch.py starts the
#      scanner node with it. Every other python3 stays unprivileged.
#   2. iw may change channels (cap_net_admin), since the scanner calls it for every hop.
#   3. The ROS library folders go into /etc/ld.so.conf.d: Linux ignores LD_LIBRARY_PATH for a
#      program holding capabilities, so without this rclpy fails to load (tested in Docker).
#   4. A systemd unit puts the T3U into monitor mode at boot (and now).
# The T3U only: never wlan0, which carries the SSH connection.
#
#   scripts/setup_scanner_pi.sh [interface]      (default wlx60156f273357; asks for sudo)
# Run it after building the workspace. Re-run after a python3 upgrade (the copy does not follow apt
# updates) or after adding a package that builds C libraries (its lib folder must be listed).
set -euo pipefail
IFACE="${1:-wlx60156f273357}"
if [ "$IFACE" = "wlan0" ]; then
  echo "Refusing: wlan0 carries the SSH connection. Use the T3U interface." >&2
  exit 1
fi
if [ ! -e "/sys/class/net/$IFACE" ]; then
  echo "No interface $IFACE (is the T3U plugged in? see 'ip link')." >&2
  exit 1
fi

sudo apt-get install -y libcap2-bin iw >/dev/null

PY="$(readlink -f "$(command -v python3)")"
sudo install -m 0755 "$PY" /usr/local/bin/python3-netcap
sudo setcap cap_net_raw,cap_net_admin+eip /usr/local/bin/python3-netcap
IW="$(readlink -f "$(command -v iw)")"
sudo setcap cap_net_admin+ep "$IW"

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
{
  echo "/opt/ros/humble/lib"
  for d in /opt/ros/humble/lib/*-linux-gnu "$ROOT"/install/*/lib; do
    if ls "$d"/*.so >/dev/null 2>&1; then echo "$d"; fi
  done
} | sudo tee /etc/ld.so.conf.d/slam-robot-ros.conf >/dev/null
sudo ldconfig
if ! grep -q slam_robot_interfaces /etc/ld.so.conf.d/slam-robot-ros.conf; then
  echo "Warning: $ROOT/install/slam_robot_interfaces/lib not found; build the workspace first, then re-run." >&2
fi

IP="$(command -v ip)"
sudo tee /etc/systemd/system/slam-robot-monitor.service >/dev/null <<EOF
[Unit]
Description=Put the T3U ($IFACE) into monitor mode for the WiFi survey
After=sys-subsystem-net-devices-$IFACE.device
BindsTo=sys-subsystem-net-devices-$IFACE.device

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=$IP link set $IFACE down
ExecStart=$IW dev $IFACE set type monitor
ExecStart=$IP link set $IFACE up
ExecStart=$IW dev $IFACE set channel 6

[Install]
WantedBy=sys-subsystem-net-devices-$IFACE.device
EOF
sudo systemctl daemon-reload
sudo systemctl enable slam-robot-monitor.service >/dev/null
sudo systemctl restart slam-robot-monitor.service

echo "capabilities:"
getcap /usr/local/bin/python3-netcap "$IW"
echo "interface:"
iw dev "$IFACE" info | grep -E "type|channel"
echo "library folders:"
cat /etc/ld.so.conf.d/slam-robot-ros.conf
echo "Done. Check (in a shell with ROS and the workspace sourced):"
echo "  /usr/local/bin/python3-netcap -c \"import rclpy, slam_robot_interfaces.action; from scapy.all import sniff; print(len(sniff(iface='$IFACE', timeout=3)), 'frames')\""
