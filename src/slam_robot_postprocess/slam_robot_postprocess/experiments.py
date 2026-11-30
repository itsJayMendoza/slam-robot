"""Numbers for the thesis experiments, straight from session folders (same cleaning as postprocess).

    experiments dwell   S1 S2 S3 ...          E2: spread of the readings within each dwell
    experiments repeat  S1 S2 S3 S4 S5        E3: spread of a point's value across repeat runs
    experiments compare ROBOT REFERENCE       E4: robot vs walk-test values at the same waypoints

S is a session folder (notification.json, records.json, waypoints.json). Values are per network
(hidden SSIDs per BSSID) per waypoint: the strongest BSSID's median over the dwell, as in the
heatmaps. Waypoints are matched by their integer ID only (no position guessing); a pair whose
measured positions differ by more than --max-offset is reported. --network limits the networks;
--json writes everything for the thesis tables.
"""
import argparse
import json
import math
import statistics
import sys
from pathlib import Path

from .clean import clean
from .config import Config
from .ingest import SessionError, check_session
from .merge import merge, network_key, waypoint_positions

TARGETS = {"dwell": 3.0, "repeat": 3.0, "compare": 6.0}     # dB, from the thesis


def session_values(session_dir, cfg=None, accept_interrupted=True):
    """{(network, waypoint_id): {"rssi", "std", "readings", "x", "y"}} plus session info."""
    cfg = cfg or Config()
    note, records, wp_def = check_session(session_dir, accept_interrupted)
    waypoints = wp_def["waypoints"]
    cl = clean(records, [w["waypoint_id"] for w in waypoints], cfg)
    positions = waypoint_positions(records, waypoints)
    best = {}
    for m in merge(cl.accepted, cfg.merge):
        if m["waypoint_id"] not in positions:
            continue
        key = (network_key(m["ssid"], m["bssid"]), m["waypoint_id"])
        cur = best.get(key)
        if cur is None or (m["rssi"], cur["bssid"]) > (cur["rssi"], m["bssid"]):
            best[key] = m
    values = {k: {"rssi": m["rssi"], "std": m["std"], "readings": m["readings"],
                  "x": positions[k[1]]["x"], "y": positions[k[1]]["y"]} for k, m in best.items()}
    meta_path = Path(session_dir) / "survey_meta.json"
    meta = json.loads(meta_path.read_text()) if meta_path.exists() else {}
    info = {"session": str(session_dir), "session_id": str(note["session_id"]),
            "status": note["status"], "dwell_s": meta.get("dwell_s"),
            "completion_time_s": meta.get("completion_time_s"),
            "accepted": len(cl.accepted), "records": len(records)}
    return values, info


def _keep(values, networks):
    return {k: v for k, v in values.items() if not networks or k[0] in networks}


def _summary(xs, target):
    xs = [x for x in xs if x is not None and not math.isnan(x)]
    if not xs:
        return {"n": 0}
    xs = sorted(xs)
    return {"n": len(xs), "mean": statistics.fmean(xs), "median": statistics.median(xs),
            "p90": xs[min(len(xs) - 1, int(math.ceil(0.9 * len(xs))) - 1)], "max": xs[-1],
            "share_within_target": sum(x <= target for x in xs) / len(xs), "target_db": target}


def dwell(sessions, networks=(), min_readings=3, cfg=None):
    """E2: per session, the std of the readings within each dwell (network x waypoint)."""
    out = []
    for s in sessions:
        values, info = session_values(s, cfg)
        values = _keep(values, networks)
        stds = [v["std"] for v in values.values() if v["readings"] >= min_readings]
        out.append({**info, "within_dwell_std_db": _summary(stds, TARGETS["dwell"]),
                    "pairs_too_few_readings": sum(v["readings"] < min_readings for v in values.values())})
    return sorted(out, key=lambda r: (r["dwell_s"] is None, r["dwell_s"] or 0))


def repeat(sessions, networks=(), cfg=None):
    """E3: for each network x waypoint heard in every run, the std of its value across runs."""
    runs = [session_values(s, cfg) for s in sessions]
    keys = set.intersection(*(set(_keep(v, networks)) for v, _ in runs))
    rows = []
    for net, wid in sorted(keys):
        vals = [v[(net, wid)]["rssi"] for v, _ in runs]
        rows.append({"network": net, "waypoint_id": wid, "values": vals,
                     "std_db": statistics.stdev(vals), "range_db": max(vals) - min(vals)})
    per_net = {}
    for r in rows:
        per_net.setdefault(r["network"], []).append(r["std_db"])
    return {"runs": [i for _, i in runs], "pairs": rows,
            "overall": _summary([r["std_db"] for r in rows], TARGETS["repeat"]),
            "per_network": {n: _summary(x, TARGETS["repeat"]) for n, x in sorted(per_net.items())}}


def compare(robot, reference, networks=(), max_offset=0.3, cfg=None):
    """E4: RMSE between the robot's and the reference (walk test) values at the same waypoint IDs."""
    rv, ri = session_values(robot, cfg)
    fv, fi = session_values(reference, cfg)
    keys = sorted(set(_keep(rv, networks)) & set(_keep(fv, networks)))
    rows, far = [], set()
    for net, wid in keys:
        a, b = rv[(net, wid)], fv[(net, wid)]
        off = math.hypot(a["x"] - b["x"], a["y"] - b["y"])
        if off > max_offset:
            far.add(wid)
        rows.append({"network": net, "waypoint_id": wid, "robot": a["rssi"], "reference": b["rssi"],
                     "diff_db": a["rssi"] - b["rssi"], "offset_m": off})

    def rmse(rs):
        return math.sqrt(statistics.fmean(r["diff_db"] ** 2 for r in rs)) if rs else None

    per_net = {}
    for r in rows:
        per_net.setdefault(r["network"], []).append(r)
    return {"robot": ri, "reference": fi, "pairs": rows, "target_db": TARGETS["compare"],
            "rmse_db": rmse(rows), "mean_diff_db": statistics.fmean(r["diff_db"] for r in rows) if rows else None,
            "per_network": {n: {"n": len(rs), "rmse_db": rmse(rs)} for n, rs in sorted(per_net.items())},
            "waypoints_far_apart": sorted(far)}


def _fmt(s):
    if not s.get("n"):
        return "no data"
    return (f"n {s['n']:3d}  mean {s['mean']:4.1f}  median {s['median']:4.1f}  p90 {s['p90']:4.1f}  "
            f"max {s['max']:4.1f} dB  | {100 * s['share_within_target']:3.0f}% <= {s['target_db']:g} dB")


def main(argv=None):
    ap = argparse.ArgumentParser(description="Thesis experiment numbers from survey sessions")
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name, helptext in (("dwell", "E2: spread within each dwell, per session"),
                           ("repeat", "E3: spread across repeat runs of the same waypoints"),
                           ("compare", "E4: robot vs reference (walk test) at the same waypoint IDs")):
        p = sub.add_parser(name, help=helptext)
        p.add_argument("sessions", nargs="+")
        p.add_argument("--network", action="append", default=[], help="only this network (repeatable)")
        p.add_argument("--json", help="write the full result here")
        if name == "compare":
            p.add_argument("--max-offset", type=float, default=0.3,
                           help="flag waypoints whose measured positions differ by more (m)")
    a = ap.parse_args(argv)
    try:
        if a.cmd == "dwell":
            res = dwell(a.sessions, a.network)
            for r in res:
                t = r["completion_time_s"]
                print(f"{Path(r['session']).name:24} dwell {r['dwell_s'] or '?':>4} s  survey "
                      f"{'?' if t is None else round(t)} s  | std within dwell: {_fmt(r['within_dwell_std_db'])}")
        elif a.cmd == "repeat":
            if len(a.sessions) < 2:
                sys.exit("repeat needs at least two sessions")
            res = repeat(a.sessions, a.network)
            print(f"{len(res['runs'])} runs, {len(res['pairs'])} network x waypoint pairs heard in every run")
            print(f"  {'overall':22} {_fmt(res['overall'])}")
            for n, s in res["per_network"].items():
                print(f"  {n[:22]:22} {_fmt(s)}")
        else:
            if len(a.sessions) != 2:
                sys.exit("compare needs exactly two sessions: ROBOT REFERENCE")
            res = compare(a.sessions[0], a.sessions[1], a.network, a.max_offset)
            if not res["pairs"]:
                print("no network x waypoint pairs in common (are the waypoint IDs the same?)")
            else:
                print(f"{len(res['pairs'])} pairs: RMSE {res['rmse_db']:.1f} dB (target <= {res['target_db']:g}), "
                      f"mean robot - reference {res['mean_diff_db']:+.1f} dB")
                for n, s in res["per_network"].items():
                    print(f"  {n[:22]:22} n {s['n']:3d}  RMSE {s['rmse_db']:.1f} dB")
                if res["waypoints_far_apart"]:
                    print(f"  FLAG waypoints measured more than {a.max_offset:g} m apart: "
                          f"{res['waypoints_far_apart']}")
    except (SessionError, ValueError) as e:
        sys.exit(f"stopped: {e}")
    if a.json:
        Path(a.json).write_text(json.dumps(res, indent=1))
        print(f"-> {a.json}")


if __name__ == "__main__":
    main()
