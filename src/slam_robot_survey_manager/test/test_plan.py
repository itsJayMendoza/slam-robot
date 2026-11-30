import math
from types import SimpleNamespace as NS

import pytest

from slam_robot_survey_manager.plan import INACCESSIBLE, PENDING, SCANNED, Stop, SurveyPlan, yaw_deg
from slam_robot_survey_manager.records import best_ap, raw_to_beacon
from slam_robot_survey_manager.settle import SettleDetector


def plan3():
    return SurveyPlan.from_waypoints([NS(id=i, x=float(i), y=0.0, yaw=0.0) for i in (1, 2, 3)])


def test_visits_in_order_and_times_the_survey():
    p = plan3()
    for t0, s in zip((10.0, 30.0, 50.0), (1, 2, 3)):
        stop = p.current()
        assert stop.id == s
        p.arrived(stop, t0)
        p.scanned(stop, t0 + 12, stop.x, stop.y, 0.0, 100, 4, "net -50 dBm")
    assert p.current() is None
    assert p.counts() == {PENDING: 0, SCANNED: 3, INACCESSIBLE: 0, "skipped": 0}
    assert p.completion_time_s() == 52.0          # first arrival 10 s to last scan done 62 s


def test_retry_once_then_inaccessible():
    p = plan3()
    stop = p.current()
    assert p.nav_failed(stop, "blocked") is True   # first failure: try again
    assert p.current() is stop
    assert p.nav_failed(stop, "blocked") is False  # second: give up
    assert stop.status == INACCESSIBLE and len(stop.notes) == 2
    assert p.current().id == 2
    assert p.position() == 2


def test_eta_from_average_stop_time():
    p = plan3()
    s1 = p.current()
    p.arrived(s1, 100.0)
    p.scanned(s1, 115.0, 1, 0, 0, 10, 1, None)
    assert p.eta_s(120.0) == pytest.approx(40.0)  # 20 s for one stop, two to go
    assert plan3().eta_s(0.0) is None


def test_duplicate_ids_rejected():
    with pytest.raises(ValueError):
        SurveyPlan([Stop(1, 0, 0, 0), Stop(1, 1, 0, 0)])


def test_meta_is_plain_data():
    p = plan3()
    m = p.to_meta()
    assert m["counts"][PENDING] == 3 and m["stops"][0]["id"] == 1


def test_settle_needs_hold_time_and_resets_on_motion():
    d = SettleDetector(0.01, 0.02, 1.0)
    d.update(0.0, 0.0, 0.0)
    d.update(0.5, 0.005, 0.0)
    assert not d.settled()
    d.update(0.8, 0.05, 0.0)                       # moved: start over
    d.update(1.5, 0.0, 0.01)
    assert not d.settled()
    d.update(2.6, 0.0, 0.0)
    assert d.settled()


def test_yaw_deg_range():
    assert yaw_deg(-math.pi / 2) == pytest.approx(270.0)
    assert yaw_deg(math.pi / 2) == pytest.approx(90.0)


def raw(**kw):
    base = dict(t_unix=1.5, bssid="aa:bb:cc:dd:ee:ff", ssid="Net", channel=6, tuned_channel=6,
                rssi_dbm=-55.0, noise_valid=False, noise_dbm=math.nan, chan_util_valid=False,
                chan_util_pct=math.nan, rejected=False, encryption="WPA2")
    base.update(kw)
    return NS(**base)


def test_raw_to_beacon_keeps_everything_and_maps_unknowns():
    b = raw_to_beacon(raw())
    assert (b.channel, b.tuned_channel, b.rssi_dbm, b.encryption) == (6, 6, -55.0, "WPA2")
    assert b.noise_dbm is None and b.chan_util_pct is None
    off = raw_to_beacon(raw(tuned_channel=3, rejected=True))   # off-channel / rejected: still kept
    assert off.tuned_channel == 3
    unk = raw_to_beacon(raw(channel=0, tuned_channel=0, rssi_dbm=math.nan, encryption="",
                            chan_util_valid=True, chan_util_pct=12.5))
    assert (unk.channel, unk.tuned_channel, unk.rssi_dbm, unk.encryption) == (None, None, None, None)
    assert unk.chan_util_pct == 12.5


def test_best_ap_prefers_targets():
    aps = [NS(ssid="Mine", bssid="1", rssi_median=-70.0), NS(ssid="Other", bssid="2", rssi_median=-40.0)]
    assert best_ap(aps) == "Other -40 dBm"
    assert best_ap(aps, ["Mine"]) == "Mine -70 dBm"
    assert best_ap([]) is None


def test_skip_and_restore():
    from slam_robot_survey_manager.plan import SKIPPED
    p = plan3()
    p.skip(2)
    assert p.find(2).status == SKIPPED
    s = p.current()
    p.arrived(s, 0.0)
    p.scanned(s, 10.0, 1, 0, 0, 5, 1, None)
    assert p.current().id == 3                     # 2 is passed over
    assert p.counts()[SKIPPED] == 1
    assert p.eta_s(10.0) == pytest.approx(10.0)    # one stop left at 10 s each; skipped one not counted
    with pytest.raises(ValueError):
        p.skip(1)                                  # already scanned
    with pytest.raises(ValueError):
        p.skip(9)                                  # no such point
    p.unskip(2)
    assert p.current().id == 2
    with pytest.raises(ValueError):
        p.unskip(3)                                # not skipped
