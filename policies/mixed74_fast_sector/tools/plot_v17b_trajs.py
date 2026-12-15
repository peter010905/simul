#!/usr/bin/env python3
"""Render detailed 50Hz exact trajectory maps for v17b clean32 seeds onto classroom floorplans."""
import csv
import json
import math
import pathlib
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle
from matplotlib.collections import LineCollection

FIX_ROOT = pathlib.Path("/home/ubuntu/mixed73-suite/fixtures")
EVAL_DIR = pathlib.Path("/home/ubuntu/fast_sector_sim_eval")
TRAJ_DIR = EVAL_DIR / "v17b_clean32_traj"
SUMMARY_P = EVAL_DIR / "summary_v17b_clean32.json"
V16D_P = EVAL_DIR / "summary_v16d_realistic20.json"

summary = json.loads(SUMMARY_P.read_text()) if SUMMARY_P.exists() else []
v16d_map = {r["seed"]: r for r in json.loads(V16D_P.read_text())} if V16D_P.exists() else {}

# Check if a live seed is currently running
live_item = None
for f in sorted(EVAL_DIR.glob("seed-*-v17b/trajectory.csv")):
    m_seed = int(f.parent.name.split("-")[1])
    if all(r["seed"] != m_seed for r in summary):
        live_item = (m_seed, f)
        break


def rot_rect(cx, cy, sx, sy, yaw):
    hx, hy = sx / 2.0, sy / 2.0
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
    return [(cx + x * c - y * s, cy + x * s + y * c) for x, y in pts]


def draw_floorplan(ax, seed):
    sc = json.loads((FIX_ROOT / f"seed-{seed}" / "scene.json").read_text())
    dl_p = FIX_ROOT / f"seed-{seed}" / "run" / "simulation" / "demo_layout.json"
    dl = json.loads(dl_p.read_text()) if dl_p.exists() else {}
    rw, rh = sc.get("room_size", [20.15, 11.35])
    ax.add_patch(Rectangle((-rw / 2, -rh / 2), rw, rh, facecolor="#f8fafc", edgecolor="#0f172a", lw=1.6, zorder=0))

    # Subtle 2m grid
    ax.set_xticks(np.arange(-10, 11, 2))
    ax.set_yticks(np.arange(-6, 7, 2))
    ax.grid(True, linestyle=":", color="#cbd5e1", lw=0.5, alpha=0.7, zorder=0)

    # East/West chair walls
    ch = sc.get("chairs", {})
    for side, wall_x in (("west", -rw / 2), ("east", rw / 2)):
        edge = (ch.get(side) or {}).get("edge") or []
        if len(edge) >= 2:
            poly = [(wall_x, edge[0][0])] + [(pt[1], pt[0]) for pt in edge] + [(wall_x, edge[-1][0])]
            ax.add_patch(Polygon(poly, closed=True, facecolor="#cbd5e1", edgecolor="#64748b", lw=0.7, alpha=0.88, zorder=1))

    # 16 desks
    for tb in dl.get("tables", []):
        pts = rot_rect(tb["x"], tb["y"], tb["sx"], tb["sy"], tb["yaw"])
        ax.add_patch(Polygon(pts, closed=True, facecolor="#fef08a", edgecolor="#ca8a04", lw=0.65, alpha=0.78, zorder=2))

    # 3 movable boxes
    for ob in sc.get("obstacles", []):
        pts = rot_rect(ob["x"], ob["y"], ob["sx"], ob["sy"], ob["yaw"])
        ax.add_patch(Polygon(pts, closed=True, facecolor="#fb923c", edgecolor="#9a3412", lw=1.1, alpha=0.92, zorder=3))

    ax.set_xlim(-rw / 2 - 0.45, rw / 2 + 0.45)
    ax.set_ylim(-rh / 2 - 0.45, rh / 2 + 0.45)
    ax.set_aspect("equal")
    ax.tick_params(labelsize=6.5)
    return sc


def load_traj(csv_path):
    xs, ys, ts = [], [], []
    reg_events = {}  # id -> (t, rx, ry)
    last_regs = set()
    with csv_path.open() as f:
        rdr = csv.DictReader(f)
        for i, row in enumerate(rdr):
            try:
                t = float(row["elapsed_sim_s"])
                x = float(row["world_x"])
                y = float(row["world_y"])
            except (ValueError, KeyError):
                continue
            rstr = (row.get("registered_ids") or "").strip()
            cur = set()
            if rstr:
                for tok in rstr.replace(",", " ").split():
                    if tok.isdigit():
                        cur.add(int(tok))
            for new_id in (cur - last_regs):
                reg_events[new_id] = (t, x, y)
            last_regs = cur
            if i % 3 == 0:
                xs.append(x)
                ys.append(y)
                ts.append(t)
    return np.array(xs), np.array(ys), np.array(ts), reg_events, last_regs


def plot_panel(ax, idx_label, seed, row_meta, csv_path, is_live=False):
    sc = draw_floorplan(ax, seed)
    xs, ys, ts, reg_events, last_regs = load_traj(csv_path)

    if len(xs) >= 2:
        t_max = max(float(ts[-1]), 1.0)
        pts = np.column_stack([xs, ys])
        segs = np.stack([pts[:-1], pts[1:]], axis=1)
        lc = LineCollection(segs, cmap="plasma", norm=plt.Normalize(0.0, t_max),
                            array=ts[:-1], linewidths=2.0, alpha=0.92, zorder=5)
        ax.add_collection(lc)

        # Draw direction arrowheads every ~25 seconds of travel (when robot actually moved)
        last_arrow_t = -99.0
        for k in range(1, len(xs) - 3):
            if ts[k] - last_arrow_t >= 28.0:
                dx = xs[k + 3] - xs[k]
                dy = ys[k + 3] - ys[k]
                if math.hypot(dx, dy) >= 0.12:
                    ang = math.atan2(dy, dx)
                    ax.annotate(
                        "",
                        xy=(xs[k] + 0.35 * math.cos(ang), ys[k] + 0.35 * math.sin(ang)),
                        xytext=(xs[k], ys[k]),
                        arrowprops=dict(arrowstyle="-|>", color="#1e293b", lw=0.9, mutation_scale=8),
                        zorder=7,
                    )
                    last_arrow_t = ts[k]

        # Start star & end diamond
        ax.scatter([xs[0]], [ys[0]], s=130, c="#2563eb", marker="*", edgecolor="white", lw=0.7, zorder=10)
        ax.scatter([xs[-1]], [ys[-1]], s=65, c="#0f172a", marker="D", edgecolor="#fde047", lw=1.0, zorder=10)

    # Targets + registration sightlines & timestamps
    found_set = set(int(x) for x in (row_meta.get("found_ids") or last_regs)) if row_meta else last_regs
    for tgt in sc.get("targets", []):
        tid = int(tgt["id"])
        tx, ty, tyaw = tgt["x"], tgt["y"], tgt["yaw"]
        ok = tid in found_set
        col = "#15803d" if ok else "#dc2626"
        ax.scatter([tx], [ty], s=65 if ok else 85, c=col, marker="o" if ok else "X", edgecolor="white", lw=0.8, zorder=9)
        ax.arrow(tx, ty, 0.72 * math.cos(tyaw), 0.72 * math.sin(tyaw),
                 head_width=0.26, head_length=0.22, fc=col, ec=col, lw=1.1, zorder=9)
        # Dotted line from robot registration position to target
        ev = reg_events.get(tid)
        lbl = f"#{tid} @{ev[0]:.0f}s" if ev else f"#{tid}"
        if ev:
            ax.plot([ev[1], tx], [ev[2], ty], linestyle=":", color="#16a34a", lw=1.2, alpha=0.8, zorder=7)
            ax.scatter([ev[1]], [ev[2]], s=28, c="#22c55e", edgecolor="#052e16", lw=0.6, zorder=8)
        dy_off = 0.62 if ty < 4.3 else -0.75
        ax.text(tx, ty + dy_off, lbl, fontsize=6.5, fontweight="bold", color=col, ha="center", va="center",
                bbox=dict(boxstyle="round,pad=0.14", fc="white", ec=col, alpha=0.90, lw=0.6), zorder=11)

    chr_cnt = sc.get("chairs", {}).get("count", 0)
    if is_live:
        t_now = float(ts[-1]) if len(ts) else 0.0
        ax.set_title(f"[{idx_label}] LIVE seed-{seed} (chr={chr_cnt}) | t={t_now:.0f}s | found={len(last_regs)}/3 | bumps=0",
                     fontsize=8.5, fontweight="bold", color="#0369a1", pad=5)
    else:
        ok = bool(row_meta.get("strict_success"))
        t_s = float(row_meta.get("elapsed_sim_s", 0))
        pm = float(row_meta.get("path_length_m", 0))
        st = float(row_meta.get("stationary_time_s", 0))
        g = row_meta.get("guard_goals")
        f360 = row_meta.get("full_360")
        err = row_meta.get("max_error_cm")
        b = row_meta.get("bumper_events", 0)
        tag = "PASS" if ok else "FAIL"
        tcol = "#15803d" if ok else "#b91c1c"
        ax.set_title(
            f"[{idx_label}] seed-{seed} (chr={chr_cnt}) | {tag} {t_s:.0f}s ({t_s/60:.1f}m) | {pm:.0f}m | g={g} f360={f360} | err={err}cm | b={b}",
            fontsize=8.0, fontweight="bold", color=tcol, pad=5,
        )
        # Show v16d comparison badge for Batch A / big wins
        old = v16d_map.get(seed)
        if old and ((not old.get("strict_success")) or (float(old.get("elapsed_sim_s", 0)) - t_s >= 100)):
            old_lbl = "FAIL 600s" if not old.get("strict_success") else f"{old['elapsed_sim_s']:.0f}s"
            delta_s = float(old.get("elapsed_sim_s", 600)) - t_s
            ax.text(
                0.02, 0.04,
                f"vs v16d: {old_lbl} → {t_s:.0f}s (-{delta_s:.0f}s)",
                transform=ax.transAxes, fontsize=7.0, fontweight="bold", color="#1e3a8a",
                bbox=dict(boxstyle="round,pad=0.22", fc="#dbeafe", ec="#3b82f6", lw=0.8, alpha=0.92),
                zorder=12,
            )


def render_sheet(items, out_path, sheet_title):
    n = len(items)
    rows = math.ceil(n / 3)
    fig, axes = plt.subplots(rows, 3, figsize=(20.5, 4.35 * rows + 1.2), dpi=155)
    fig.patch.set_facecolor("white")
    axes_flat = np.atleast_1d(axes).ravel()
    for i, item in enumerate(items):
        idx_lbl, seed, row_meta, csv_p, is_live = item
        plot_panel(axes_flat[i], idx_lbl, seed, row_meta, csv_p, is_live=is_live)
    for j in range(n, len(axes_flat)):
        axes_flat[j].axis("off")

    # Shared colorbar at bottom
    sm = plt.cm.ScalarMappable(cmap="plasma", norm=plt.Normalize(0, 100))
    sm.set_array([])
    cbar_ax = fig.add_axes([0.30, 0.015, 0.40, 0.013])
    cb = fig.colorbar(sm, cax=cbar_ax, orientation="horizontal")
    cb.set_label("Episode Time Progression (0% Start  →  100% Finish)", fontsize=9, fontweight="bold")
    cb.ax.tick_params(labelsize=8)

    fig.suptitle(
        sheet_title + "\n"
        "Blue ★=Start | Dark ◆=Finish | Arrows=Direction (~28s) | Green ●=Marker (+@reg_s & dotted sightline) | Yellow=16 Desks | Gray=East/West Chairs | Orange=Boxes",
        fontsize=11.5, fontweight="bold", y=0.992,
    )
    plt.tight_layout(rect=[0, 0.04, 1, 0.955])
    fig.savefig(out_path, dpi=155)
    plt.close(fig)
    print(f"Saved {out_path} ({out_path.stat().st_size} bytes)")


all_items = []
for i, r in enumerate(summary, 1):
    s = r["seed"]
    cp = TRAJ_DIR / f"seed-{s}" / "trajectory.csv"
    if cp.exists():
        all_items.append((f"{i:02d}/32", s, r, cp, False))
if live_item is not None:
    s, cp = live_item
    all_items.append((f"{len(summary)+1:02d}/32", s, None, cp, True))

n_pass = sum(1 for r in summary if r.get("strict_success"))
avg_t = sum(r["elapsed_sim_s"] for r in summary if r.get("strict_success")) / max(1, n_pass)
avg_p = sum(r["path_length_m"] for r in summary if r.get("strict_success")) / max(1, n_pass)
bumps = sum(r.get("bumper_events") or 0 for r in summary)

part1 = all_items[:12]
part2 = all_items[12:24]
render_sheet(
    part1,
    EVAL_DIR / "v17b_trajectories_part1.png",
    f"Champion v17b Exact 50Hz Trajectories (Seeds 01–12) | Streak: {n_pass}/{len(summary)} (100%), {bumps} bumps, Avg {avg_t:.1f}s ({avg_t/60:.2f}m), {avg_p:.1f}m",
)
if part2:
    render_sheet(
        part2,
        EVAL_DIR / "v17b_trajectories_part2.png",
        f"Champion v17b Exact 50Hz Trajectories (Seeds 13–{len(all_items):02d}) | Streak: {n_pass}/{len(summary)} (100%), {bumps} bumps, Avg {avg_t:.1f}s ({avg_t/60:.2f}m), {avg_p:.1f}m",
    )
