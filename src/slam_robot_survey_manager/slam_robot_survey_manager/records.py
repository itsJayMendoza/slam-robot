"""Scan results (ScanAtWaypoint RawReading messages) to the session's beacon records.

The data contract: one record per beacon, nothing filtered on the Pi (off-channel frames and the
outlier filter's rejects are kept; the laptop cleans). So every RawReading becomes a Beacon and
goes through the same SessionWriter as the hand-carried walk survey.
"""
import math

from slam_robot_wifi_scanner.beacon import Beacon


def _opt(valid, value):
    return float(value) if valid and not math.isnan(value) else None


def raw_to_beacon(r) -> Beacon:
    return Beacon(
        t_unix=float(r.t_unix),
        bssid=r.bssid,
        ssid=r.ssid,
        channel=int(r.channel) or None,
        rssi_dbm=None if math.isnan(r.rssi_dbm) else float(r.rssi_dbm),
        noise_dbm=_opt(r.noise_valid, r.noise_dbm),
        chan_util_pct=_opt(r.chan_util_valid, r.chan_util_pct),
        tuned_channel=int(r.tuned_channel) or None,
        encryption=r.encryption or None,
    )


def best_ap(aps, target_ssids=()):
    """Text for the live display: the strongest target network, else the strongest of all."""
    pool = [a for a in aps if a.ssid in target_ssids] if target_ssids else []
    pool = pool or list(aps)
    if not pool:
        return None
    a = max(pool, key=lambda a: a.rssi_median)
    return f"{a.ssid or a.bssid} {a.rssi_median:.0f} dBm"
