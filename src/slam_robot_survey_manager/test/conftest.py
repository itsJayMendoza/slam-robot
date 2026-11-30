import sys
from pathlib import Path

# the scanner package is a sibling source tree; make it importable without a colcon build
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "slam_robot_wifi_scanner"))
