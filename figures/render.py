"""Render the published figures from native LiDAR output and recorded evidence."""

import argparse
import json
from pathlib import Path
import struct

import matplotlib

matplotlib.use("Agg")

from matplotlib import pyplot as plt
from matplotlib.colors import LinearSegmentedColormap, Normalize
from matplotlib.patches import Rectangle
from matplotlib.ticker import PercentFormatter

ROOT = Path(__file__).resolve().parents[1]
BG, PANEL = "#0a1424", "#101e33"
TEXT, MUTED, GRID = "#f4f7fc", "#a9bdd6", "#2a3d58"
TEAL, AMBER = "#61e1d5", "#ffcb7c"
HEIGHT = LinearSegmentedColormap.from_list("height", ["#46c7e6", "#747cfc", "#c993ff", "#ffcf74"])
plt.rcParams.update({
    "font.family": "DejaVu Sans", "axes.labelcolor": MUTED, "axes.edgecolor": GRID,
    "xtick.color": MUTED, "ytick.color": MUTED, "font.size": 10, "text.color": TEXT,
    "figure.facecolor": BG, "axes.facecolor": PANEL,
})


def heading(fig, title, caption):
    fig.text(.055, .932, title, fontsize=22, weight="bold", va="top")
    fig.text(.056, .86, caption, fontsize=10.4, color=MUTED, va="top")


def export(fig, output, filename):
    fig.savefig(output / filename, dpi=140, facecolor=BG, metadata={"Software": "RAGE-LiDAR-Lab"})
    plt.close(fig)


def point_cloud(ply, output):
    header, separator, payload = ply.read_bytes().partition(b"end_header\n")
    assert separator and b"format binary_little_endian 1.0" in header, "expected the lab's binary PLY"
    assert b"comment LV synthetic scene, world XYZ metres\n" in header, "expected the synthetic lab fixture"
    declared = next(int(line.split()[-1]) for line in header.splitlines() if line.startswith(b"element vertex "))
    points = [row[:3] for row in struct.iter_unpack("<ffffIIBB", payload)]
    assert len(points) == declared and points
    zoom = 32
    central = [(x, y, z) for x, y, z in points if abs(x) <= zoom and abs(y) <= zoom]
    assert central
    height = Normalize(0, max(z for _, _, z in points))
    fig = plt.figure(figsize=(12.4, 6.6))
    heading(fig, "LiDAR V synthetic urban scan",
            f"{len(points):,} native LiDAR returns  /  World coordinates in metres  /  Offline fixture")

    detail = fig.add_axes((.058, .12, .59, .66), projection="3d", computed_zorder=False)
    detail.set_proj_type("ortho")
    x, y, z = zip(*central)
    detail.scatter(x, y, z, c=z, cmap=HEIGHT, norm=height, s=2.7, linewidths=0, depthshade=False)
    detail.set(xlim=(-zoom, zoom), ylim=(-zoom, zoom), zlim=(0, 18))
    detail.set_box_aspect((1, 1, .34))
    detail.view_init(elev=27, azim=-59)
    for axis in (detail.xaxis, detail.yaxis, detail.zaxis):
        axis.set_pane_color((0.063, 0.118, 0.200, 1))
        axis.set_ticks([])
    detail.grid(False)
    detail.set_facecolor(BG)
    fig.text(.062, .117, "Oblique detail · central 64 × 64 m", fontsize=11, weight="bold")

    overview = fig.add_axes((.693, .19, .26, .545))
    x, y, z = zip(*points)
    plot = overview.scatter(x, y, c=z, cmap=HEIGHT, norm=height, s=2.3, linewidths=0)
    overview.add_patch(Rectangle((-zoom, -zoom), 2 * zoom, 2 * zoom, fill=False,
                                 edgecolor=TEXT, linewidth=1.2, linestyle="--"))
    overview.set(xlabel="X (m)", ylabel="Y (m)", xlim=(-102, 102), ylim=(-102, 102), aspect="equal")
    overview.set_xticks((-80, 0, 80))
    overview.set_yticks((-80, 0, 80))
    overview.set_title("Full footprint", color=TEXT, fontsize=11, loc="left")
    colorbar = fig.colorbar(plot, cax=fig.add_axes((.714, .09, .205, .02)), orientation="horizontal")
    colorbar.set_ticks((0, 8, 16))
    fig.text(.817, .129, "Height (m)", color=MUTED, ha="center", fontsize=9)
    export(fig, output, "lidar-point-cloud.png")


def bvh(output):
    summary = json.loads((ROOT / "continuation/mission-06/bvh/evidence-final/summary.json").read_text())
    rates = (0, 25, 50, 100)
    records = [summary["comparisons"][f"both:{q}"] for q in (0, 1, 2, 4)]
    fig = plt.figure(figsize=(10.5, 5.2))
    heading(fig, "BVH rebuild cadence",
            "Two-level SAH minus median split · millisecond differences with 95% block-bootstrap intervals")
    for pos, key, title, color in ((.09, "submit", "Paired median", TEAL), (.555, "p95_submit", "p95 difference", AMBER)):
        ax = fig.add_axes((pos, .19, .38, .56))
        y = [s[key]["estimate_ms"] for s in records]
        lo, hi = zip(*(s[key]["interval_95_ms"] for s in records))
        ax.axhline(0, color=MUTED, linewidth=1, linestyle="--")
        ax.errorbar(rates, y, yerr=[[v - a for v, a in zip(y, lo)], [b - v for v, b in zip(y, hi)]],
                    fmt="o", markersize=7, color=color, capsize=5, elinewidth=2)
        ax.set(xlim=(-8, 108), xlabel="Scans that rebuild meshes", ylabel="SAH − median (ms)")
        ax.set_xticks(rates, [f"{value}%" for value in rates])
        ax.set_title(title, fontsize=12, weight="bold", color=TEXT, loc="left", pad=10)
        ax.grid(axis="y", color=GRID, alpha=.55)
        ax.set_axisbelow(True)
    export(fig, output, "bvh-cadence.png")


def close_layers(output):
    sweep = json.loads((ROOT / "continuation/mission-07/seams/evidence/sweep.json").read_text())["totals"]
    variants = ("reference", "plane", "world", "hybrid", "hybrid_f32")
    names = ("Reference", "Local plane", "World plane", "Hybrid", "Hybrid + binary32")
    total = sweep["world"]["two_interfaces"]
    assert all(sweep[k]["two_interfaces"] == total for k in variants)
    count = [sweep[k]["merged"] for k in variants]
    share = [n / total for n in count]
    fig = plt.figure(figsize=(10.2, 5.2))
    heading(fig, "False merges of distinct LiDAR layers",
            f"{total:,} synthetic shots with two interfaces according to the rational oracle")
    ax = fig.add_axes((.221, .17, .694, .60))
    bars = ax.barh(names, share, color=[TEAL] * 3 + [AMBER] * 2, height=.54)
    ax.invert_yaxis()
    ax.xaxis.set_major_formatter(PercentFormatter(1.0))
    ax.set(xlim=(0, .30), xlabel="Share of shots with an incorrect merge")
    ax.grid(axis="x", color=GRID, alpha=.68)
    ax.set_axisbelow(True)
    for bar, n, fraction in zip(bars, count, share):
        ax.text(fraction + .008, bar.get_y() + bar.get_height() / 2,
                f"{n:,}  ({fraction:.2%})", va="center", color=TEXT, fontsize=10)
    export(fig, output, "lidar-false-merges.png")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cloud", type=Path, help="dense-motion.ply from the native offline benchmark")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    point_cloud(args.cloud, args.output)
    bvh(args.output)
    close_layers(args.output)


if __name__ == "__main__":
    main()
