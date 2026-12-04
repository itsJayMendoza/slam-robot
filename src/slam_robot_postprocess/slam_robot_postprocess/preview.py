"""Quick-look heatmap of a processed session (needs matplotlib; meant for the laptop).

  heatmap_preview data/sessions/001/processed --map data/sessions/001/map/map.yaml \\
      --network "Yumi 2.4G" --out data/sessions/001/processed/preview_heatmap.png

Two panels on one colour scale: the chosen network, and the all-networks view (strongest network
per cell). Cells further than --extrap metres from every measured spot are faded and hatched,
because their values are extrapolated rather than measured. The view is cropped to the mapped
floor around the measured spots (--margin), so a SLAM map's unexplored surroundings stay out.
"""
import argparse
import json
import re
from pathlib import Path

import numpy as np

from slam_robot_waypoints.grid import FREE, load_map_yaml

INK, INK2, MUTED, SURF, WALL = "#0b0b0b", "#52514e", "#898781", "#fcfcfb", "#c3c2b7"
BLUE_RAMP = ["#cde2fb", "#b7d3f6", "#9ec5f4", "#86b6ef", "#6da7ec", "#5598e7", "#3987e5",
             "#2a78d6", "#256abf", "#1c5cab", "#184f95", "#104281", "#0d366b"]


def _safe(name):
    return re.sub(r"[^A-Za-z0-9._-]+", "_", name).strip("_") or "network"


def free_bbox(map_yaml):
    """Bounding box (x0, y0, x1, y1) of the free floor on the map, in metres."""
    occ = load_map_yaml(map_yaml)
    rows, cols = np.nonzero(occ.data == FREE)
    r = occ.resolution
    return (occ.origin_x + cols.min() * r, occ.origin_y + rows.min() * r,
            occ.origin_x + (cols.max() + 1) * r, occ.origin_y + (rows.max() + 1) * r)


def view_box(free, ox, oy, cell, px, py, margin):
    """Crop box (x0, x1, y0, y1): the free cells within `margin` of the measured spots' bounding
    box, plus the margin (the floor near the survey, not the whole map)."""
    bx0, bx1, by0, by1 = px.min() - margin, px.max() + margin, py.min() - margin, py.max() + margin
    j, i = np.nonzero(free)
    cx, cy = ox + (i + 0.5) * cell, oy + (j + 0.5) * cell
    near = (cx >= bx0) & (cx <= bx1) & (cy >= by0) & (cy <= by1)
    if near.any():
        bx0, bx1 = min(bx0, cx[near].min() - cell), max(bx1, cx[near].max() + cell)
        by0, by1 = min(by0, cy[near].min() - cell), max(by1, cy[near].max() + cell)
    return bx0, bx1, by0, by1


def render(processed, map_yaml, network, out, extrap_m=0.8, vmin=None, vmax=None, title=None,
           margin_m=0.75, method="IDW"):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import LinearSegmentedColormap, ListedColormap
    from matplotlib.patches import Patch

    d = Path(processed)
    load = lambda n: json.loads((d / n).read_text())
    grid, sets, summary = load("grid.json"), load("sets.json"), load("summary.json")
    if network not in sets:
        raise SystemExit(f"network {network!r} not in this session; choose from {list(sets)}")
    A, U, C = grid["cells_across"], grid["cells_up"], grid["cell_size_m"]
    ox, oy = grid["origin_x"], grid["origin_y"]
    extent = [ox, ox + A * C, oy, oy + U * C]
    free = np.array(grid["free"], bool).reshape(U, A)

    def surface(name):
        v = np.array([np.nan if x is None else x for x in load(name)["values"]], float).reshape(U, A)
        v[~free] = np.nan
        return v

    if not (d / f"{method}_{_safe(network)}.json").exists():
        status = summary["methods"].get(method, {}).get(network, "not run")
        raise SystemExit(f"no {method} result for {network!r}: {status}")
    one, alldoc = surface(f"{method}_{_safe(network)}.json"), load(f"{method}_ALL.json")
    allv = surface(f"{method}_ALL.json")
    strongest = np.array(alldoc["strongest"]).reshape(U, A)
    pts = sets[network]
    px, py = np.array([p["x"] for p in pts]), np.array([p["y"] for p in pts])
    xs, ys = ox + (np.arange(A) + 0.5) * C, oy + (np.arange(U) + 0.5) * C
    gx, gy = np.meshgrid(xs, ys)
    dist = np.min(np.hypot(gx[..., None] - px, gy[..., None] - py), axis=-1)
    extrap = (dist > extrap_m) & free
    finite = np.concatenate([one[np.isfinite(one)], allv[np.isfinite(allv)]])
    vmin = vmin if vmin is not None else 5 * np.floor(finite.min() / 5)
    vmax = vmax if vmax is not None else 5 * np.ceil(finite.max() / 5)
    vx0, vx1, vy0, vy1 = view_box(free, ox, oy, C, px, py, margin_m)

    plt.rcParams.update({"hatch.color": INK2, "hatch.linewidth": 0.6, "font.size": 10,
                         "text.color": INK, "axes.labelcolor": INK2, "xtick.color": MUTED,
                         "ytick.color": MUTED, "axes.edgecolor": WALL})
    cmap = LinearSegmentedColormap.from_list("blue", BLUE_RAMP)
    fig, axes = plt.subplots(1, 2, figsize=(9.2, 6.2), facecolor=SURF, constrained_layout=True)
    names = alldoc["networks"]
    hatch_mask = np.where(extrap, 1.0, np.nan)
    for ax, v, label in ((axes[0], one, network), (axes[1], allv, "All networks (strongest at each cell)")):
        ax.set_facecolor(WALL)                   # walls, unknown space and off-map: not floor
        im = ax.imshow(v, extent=extent, origin="lower", cmap=cmap, vmin=vmin, vmax=vmax,
                       interpolation="nearest")
        ax.imshow(hatch_mask, extent=extent, origin="lower", cmap=ListedColormap([SURF]), alpha=0.55,
                  interpolation="nearest")
        ax.contourf(gx, gy, extrap.astype(float), levels=[0.5, 1.5], colors="none", hatches=["//"])
        ax.scatter(px, py, s=46, color=INK, edgecolors=SURF, linewidths=1.6, zorder=3)
        ax.set_title(label, loc="left", fontsize=11, color=INK, pad=8)
        ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
        ax.set_xlim(vx0, vx1); ax.set_ylim(vy0, vy1); ax.set_aspect("equal")
    box = dict(boxstyle="round,pad=0.15", fc=SURF, ec="none", alpha=0.85)
    winners = {}
    for p in pts:
        j, i = int((p["y"] - oy) // C), int((p["x"] - ox) // C)
        # number above the spot, value below: neighbours 0.5 m apart no longer overprint each other
        axes[0].annotate(str(p["waypoint_id"]), (p["x"], p["y"]), xytext=(0, 6), textcoords="offset points",
                         ha="center", va="bottom", fontsize=7.5, color=INK2)
        axes[0].annotate(f"{p['rssi']:.0f}", (p["x"], p["y"]), xytext=(0, -6), textcoords="offset points",
                         ha="center", va="top", fontsize=8.5, color=INK, bbox=box)
        axes[1].annotate(f"{allv[j, i]:.0f}", (p["x"], p["y"]), xytext=(0, -6), textcoords="offset points",
                         ha="center", va="top", fontsize=8.5, color=INK, bbox=box)
        winners[names[strongest[j, i]]] = winners.get(names[strongest[j, i]], 0) + 1
    axes[1].text(0.0, -0.13, "strongest at the spots: " + ", ".join(
        f"{n} ({k})" for n, k in sorted(winners.items(), key=lambda kv: -kv[1])),
        transform=axes[1].transAxes, fontsize=8.5, color=INK2, va="top")
    cb = fig.colorbar(im, ax=axes, shrink=0.55, pad=0.02)
    cb.set_label(f"RSSI (dBm), {method} estimate"); cb.outline.set_visible(False)
    cb.ax.tick_params(color=MUTED, labelcolor=INK2)
    cb.set_ticks(np.arange(vmin, vmax + 1, 5))
    fig.legend(handles=[Patch(facecolor=WALL, label="wall / unknown / outside the map"),
                        Patch(facecolor="#e8eef6", edgecolor=MUTED, hatch="//",
                              label=f"extrapolated: more than {extrap_m:g} m from a measured spot"),
                        plt.Line2D([], [], marker="o", ls="", color=INK, markeredgecolor=SURF,
                                   markersize=8, label="measured spot: number, median dBm")],
               loc="lower center", ncol=3, frameon=False, fontsize=8.5, bbox_to_anchor=(0.45, -0.07))
    g = summary["grid"]
    how = f"IDW, power {summary['config']['idw_power']:g}" if method == "IDW" else \
        f"Ordinary Kriging, {summary['config']['kriging_model']} variogram"
    fig.suptitle(title or f"Session {summary['session_id']}: {len(pts)} spots ({how}, {g['cell_size_m']:g} m cells)",
                 x=0.02, ha="left", fontsize=12, color=INK)
    fig.savefig(out, dpi=150, facecolor=SURF, bbox_inches="tight")
    plt.close(fig)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description="Quick-look heatmap of a processed session")
    ap.add_argument("processed", help="the session's processed/ folder")
    ap.add_argument("--map", required=True, help="the floor's map.yaml")
    ap.add_argument("--network", required=True, help="network (SSID) for the left panel")
    ap.add_argument("--out", help="PNG path (default <processed>/preview_heatmap.png)")
    ap.add_argument("--extrap", type=float, default=0.8, help="metres from a measured spot")
    ap.add_argument("--margin", type=float, default=0.75, help="metres of floor shown around the spots")
    ap.add_argument("--method", choices=("IDW", "Kriging"), default="IDW")
    ap.add_argument("--title")
    args = ap.parse_args(argv)
    out = args.out or str(Path(args.processed) / "preview_heatmap.png")
    print(render(args.processed, args.map, args.network, out, args.extrap, title=args.title,
                 margin_m=args.margin, method=args.method))


if __name__ == "__main__":
    main()
