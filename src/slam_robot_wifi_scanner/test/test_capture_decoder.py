import subprocess
import sys
from pathlib import Path

PKG = str(Path(__file__).resolve().parents[1])


def test_live_scanner_registers_radiotap_before_sniffing():
    """A fresh interpreter (nothing of scapy imported yet), like the scanner node at start-up:
    creating the LiveScanner must make the monitor link type decode as RadioTap. A beacon frame
    sniffed before that stays raw bytes, which recorded nothing in a whole survey once."""
    code = (
        "import sys; sys.path.insert(0, %r)\n"
        "from slam_robot_wifi_scanner.capture import LiveScanner\n"
        "LiveScanner('lo', [1], 0.2)\n"
        "from scapy.config import conf\n"
        "from scapy.data import DLT_IEEE802_11_RADIO\n"
        "print(conf.l2types[DLT_IEEE802_11_RADIO].__name__)\n" % PKG)
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True)
    assert out.stdout.strip() == "RadioTap"
