import math

import pytest
from conftest import T0, write_session

from slam_robot_postprocess.experiments import compare, dwell, repeat

NET = ("AA:00:00:00:00:01", "LabNet", 6)
WPS = [{"waypoint_id": 1, "x": 0.0, "y": 0.0}, {"waypoint_id": 2, "x": 1.0, "y": 0.0}]


def session(tmp_path, name, values, dwell_s=None, shift=0.0):
    """values: {waypoint_id: [rssi, ...]} for one network, on-channel."""
    recs = []
    for wid, rssis in values.items():
        x = WPS[wid - 1]["x"] + shift
        for k, rssi in enumerate(rssis):
            recs.append({"session_id": name, "seq": len(recs) + 1, "timestamp": T0 + wid * 100 + k,
                         "waypoint_id": wid, "x": x, "y": 0.0, "heading": 0.0, "bssid": NET[0],
                         "ssid": NET[1], "channel": NET[2], "tuned_channel": NET[2], "rssi": rssi,
                         "encryption": "WPA2"})
    d = write_session(tmp_path / name, recs, WPS, session_id=name)
    if dwell_s is not None:
        (d / "survey_meta.json").write_text(f'{{"dwell_s": {dwell_s}, "completion_time_s": 100}}')
    return str(d)


def test_dwell_reports_within_dwell_spread(tmp_path):
    steady = session(tmp_path, "s10", {1: [-50, -50, -51, -50], 2: [-60, -60, -60, -61]}, dwell_s=10)
    noisy = session(tmp_path, "s5", {1: [-50, -56, -44, -50], 2: [-60, -66, -54, -60]}, dwell_s=5)
    res = dwell([steady, noisy])
    assert [r["dwell_s"] for r in res] == [5, 10]                 # sorted by dwell
    assert res[0]["within_dwell_std_db"]["mean"] > 3 > res[1]["within_dwell_std_db"]["mean"]


def test_repeat_std_across_runs(tmp_path):
    runs = [session(tmp_path, f"r{i}", {1: [v] * 3, 2: [-60] * 3}) for i, v in enumerate((-50, -52, -54))]
    res = repeat(runs)
    by_wp = {r["waypoint_id"]: r for r in res["pairs"]}
    assert by_wp[1]["std_db"] == pytest.approx(2.0) and by_wp[1]["range_db"] == 4
    assert by_wp[2]["std_db"] == 0
    assert res["overall"]["share_within_target"] == 1.0


def test_compare_rmse_and_far_waypoints(tmp_path):
    robot = session(tmp_path, "robot", {1: [-50] * 3, 2: [-60] * 3}, shift=0.5)
    walk = session(tmp_path, "walk", {1: [-53] * 3, 2: [-56] * 3})
    res = compare(robot, walk)
    assert res["rmse_db"] == pytest.approx(math.sqrt((9 + 16) / 2))
    assert res["mean_diff_db"] == pytest.approx(-0.5)
    assert res["waypoints_far_apart"] == [1, 2]                  # positions 0.5 m apart
