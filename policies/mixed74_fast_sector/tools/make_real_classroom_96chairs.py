#!/usr/bin/env python3
"""Generate realistic 16-desk x 96-chair fixtures where each chair's 4 thin legs appear as dots on 2D LiDAR."""
import json
import math
import pathlib
import random
import shutil
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches

SRC_ROOT = pathlib.Path("/home/ubuntu/mixed73-suite/fixtures")
DST_ROOT = pathlib.Path("/home/ubuntu/fast_sector_sim_eval/fixtures_96chairs")


def make_chair_xml(idx, cx, cy, yaw):
    """Build 4 thin 3x3cm legs (visible as dots on 2D LiDAR) + seat at z=0.46m (above LiDAR)."""
    c, s = math.cos(yaw), math.sin(yaw)
    leg_offsets = [(-0.19, -0.19), (-0.19, 0.19), (0.19, -0.19), (0.19, 0.19)]
    vis_els = []
    col_els = []
    for li, (lx, ly) in enumerate(leg_offsets):
        wx = cx + c * lx - s * ly
        wy = cy + s * lx + c * ly
        pose_txt = f"{wx:.4f} {wy:.4f} 0.2200 0 0 {yaw:.4f}"
        v = ET.Element("visual", name=f"rc_{idx}_leg{li}_visual")
        ET.SubElement(v, "pose").text = pose_txt
        g = ET.SubElement(v, "geometry")
        ET.SubElement(ET.SubElement(g, "box"), "size").text = "0.050 0.050 0.44"
        mat = ET.SubElement(v, "material")
        ET.SubElement(mat, "ambient").text = "0.22 0.24 0.28 1"
        ET.SubElement(mat, "diffuse").text = "0.22 0.24 0.28 1"
        vis_els.append(v)

        col = ET.Element("collision", name=f"rc_{idx}_leg{li}_collision")
        ET.SubElement(col, "pose").text = pose_txt
        cg = ET.SubElement(col, "geometry")
        ET.SubElement(ET.SubElement(cg, "box"), "size").text = "0.050 0.050 0.44"
        col_els.append(col)

    # Seat at z=0.46m (above TurtleBot4 2D LiDAR plane z~0.20-0.25m, so LiDAR sees legs as dots!)
    seat_pose = f"{cx:.4f} {cy:.4f} 0.4600 0 0 {yaw:.4f}"
    sv = ET.Element("visual", name=f"rc_{idx}_seat_visual")
    ET.SubElement(sv, "pose").text = seat_pose
    sg = ET.SubElement(sv, "geometry")
    ET.SubElement(ET.SubElement(sg, "box"), "size").text = "0.42 0.42 0.04"
    smat = ET.SubElement(sv, "material")
    ET.SubElement(smat, "ambient").text = "0.18 0.26 0.42 1"
    ET.SubElement(smat, "diffuse").text = "0.18 0.26 0.42 1"
    vis_els.append(sv)

    scol = ET.Element("collision", name=f"rc_{idx}_seat_collision")
    ET.SubElement(scol, "pose").text = seat_pose
    scg = ET.SubElement(scol, "geometry")
    ET.SubElement(ET.SubElement(scg, "box"), "size").text = "0.42 0.42 0.04"
    col_els.append(scol)
    return vis_els, col_els


def build_fixture(seed, render_png=None):
    src = SRC_ROOT / f"seed-{seed}"
    dst = DST_ROOT / f"seed-{seed}-96c"
    if dst.exists():
        shutil.rmtree(dst)
    shutil.copytree(src, dst)

    sc = json.loads((dst / "scene.json").read_text())
    sdf_p = dst / "world" / "osp_studio.sdf"
    tree = ET.parse(sdf_p)
    root = tree.getroot()
    world = root.find("world")

    # Collect avoid zones: robot spawn, movable boxes, targets
    sp = sc.get("robot_spawn", {})
    avoid_pts = []
    if "x" in sp:
        avoid_pts.append((float(sp["x"]), float(sp["y"]), 0.72))
    for o in sc.get("obstacles", []):
        if isinstance(o, dict) and "x" in o:
            r = 0.5 * math.hypot(float(o.get("sx", 0.6)), float(o.get("sy", 0.6))) + 0.30
            avoid_pts.append((float(o["x"]), float(o["y"]), r))
    for t in sc.get("targets", []):
        avoid_pts.append((float(t["x"]), float(t["y"]), 0.55))

    # Extract all 16 desks
    desks = []
    for m in root.iter("model"):
        if m.attrib.get("name") == "demo_furniture":
            for v in m.iter("visual"):
                if "_top_" in v.attrib.get("name", ""):
                    p = [float(x) for x in v.find("pose").text.split()]
                    sz = [float(x) for x in v.find(".//box/size").text.split()]
                    desks.append((p[0], p[1], p[5], sz[0], sz[1]))

    # Remove old chair_clusters model if present
    for m in list(world.findall("model")):
        if m.attrib.get("name") == "chair_clusters":
            world.remove(m)

    # Create new chair_clusters with 6 chairs per desk (3 on each long side) + realistic noise
    rng = random.Random(seed * 1000 + 96)
    cm = ET.SubElement(world, "model", name="chair_clusters")
    ET.SubElement(cm, "static").text = "true"
    link = ET.SubElement(cm, "link", name="chairs")

    placed_chairs = []
    idx = 0
    for dx, dy, dyaw, sx, sy in desks:
        c, s = math.cos(dyaw), math.sin(dyaw)
        # Long axis is sx (~2.0m), short axis is sy (~0.98m)
        long_slots = (-0.64, 0.0, 0.64)
        for side in (-1.0, 1.0):
            for u0 in long_slots:
                # Realistic position & yaw noise (partially tucked under desk, some pulled out)
                u = u0 + rng.uniform(-0.06, 0.06)
                v = side * (sy * 0.5 + rng.uniform(-0.04, 0.20))
                wx = dx + c * u - s * v
                wy = dy + s * u + c * v
                cyaw = dyaw + (math.pi / 2 if side < 0 else -math.pi / 2) + rng.uniform(-0.30, 0.30)
                if any(math.hypot(wx - ax, wy - ay) < ar for ax, ay, ar in avoid_pts):
                    continue
                if any(math.hypot(wx - px, wy - py) < 0.45 for px, py, _ in placed_chairs):
                    continue
                vis_els, col_els = make_chair_xml(idx, wx, wy, cyaw)
                for el in col_els:
                    link.append(el)
                for el in vis_els:
                    link.append(el)
                placed_chairs.append((wx, wy, cyaw))
                idx += 1

    tree.write(sdf_p, encoding="utf-8", xml_declaration=True)
    print(f"seed-{seed}-96c: desks={len(desks)}, placed_chairs={len(placed_chairs)} (4 thin 3cm leg collisions each)")

    if render_png:
        fig, ax = plt.subplots(figsize=(14, 8), dpi=160)
        ax.set_facecolor("#0f172a")
        fig.patch.set_facecolor("#0f172a")

        def draw_box(x, y, yaw, w, h, fc, ec, alpha=0.7, lw=0.8, z=2):
            rect = patches.Rectangle((-w/2, -h/2), w, h, facecolor=fc, edgecolor=ec, alpha=alpha, lw=lw, zorder=z)
            rect.set_transform(matplotlib.transforms.Affine2D().rotate(yaw).translate(x, y) + ax.transData)
            ax.add_patch(rect)

        for m in root.iter("model"):
            if m.attrib.get("name") == "slam_room":
                for vis in m.iter("visual"):
                    b = vis.find(".//box/size")
                    pel = vis.find("pose")
                    if b is not None and pel is not None:
                        sz = [float(x) for x in b.text.split()]
                        p = [float(x) for x in pel.text.split()]
                        draw_box(p[0], p[1], p[5], sz[0], sz[1], "#94a3b8", "#cbd5e1", 0.85, 0.5, 2)

        for dx, dy, dyaw, sx, sy in desks:
            draw_box(dx, dy, dyaw, sx, sy, "#475569", "#94a3b8", 0.55, 1.2, 3)

        for cx, cy, cyaw in placed_chairs:
            draw_box(cx, cy, cyaw, 0.42, 0.42, "#f59e0b", "#fde68a", 0.60, 0.7, 4)
            # Draw the 4 LiDAR-visible leg dots
            c, s = math.cos(cyaw), math.sin(cyaw)
            lx = [cx + c*ox - s*oy for ox, oy in [(-0.19,-0.19),(-0.19,0.19),(0.19,-0.19),(0.19,0.19)]]
            ly = [cy + s*ox + c*oy for ox, oy in [(-0.19,-0.19),(-0.19,0.19),(0.19,-0.19),(0.19,0.19)]]
            ax.scatter(lx, ly, c="#fef08a", s=6, zorder=5)

        for o in sc.get("obstacles", []):
            if isinstance(o, dict) and "x" in o:
                draw_box(o["x"], o["y"], o.get("yaw", 0.), o.get("sx", 0.6), o.get("sy", 0.6), "#a855f7", "#f3e8ff", 0.85, 1.4, 6)
        if "x" in sp:
            ax.scatter([sp["x"]], [sp["y"]], c="#0ea5e9", s=140, zorder=8, edgecolors="white", lw=1.5)
        for t in sc.get("targets", []):
            ax.scatter([t["x"]], [t["y"]], c="#22c55e", s=150, zorder=9, edgecolors="white", lw=1.5)
            ax.text(t["x"]+0.3, t["y"]+0.3, f"ID {t['id']}", color="#86efac", fontsize=10, fontweight="bold",
                    bbox=dict(boxstyle="round,pad=0.2", fc="#0f172a", ec="#22c55e", alpha=0.9), zorder=10)

        rw, rh = sc.get("room_size", [20.15, 11.35])
        legend_items = [
            patches.Patch(facecolor="#475569", edgecolor="#94a3b8", alpha=0.65, label=f"Desks ({len(desks)})"),
            patches.Patch(facecolor="#f59e0b", edgecolor="#fde68a", alpha=0.7, label=f"Chairs tucked under desks ({len(placed_chairs)}, 4-leg dot LiDAR)"),
            patches.Patch(facecolor="#a855f7", edgecolor="#f3e8ff", alpha=0.85, label="Movable boxes"),
            plt.Line2D([0],[0], marker="o", color="w", markerfacecolor="#22c55e", markersize=9, lw=0, label="ArUco Markers"),
            plt.Line2D([0],[0], marker="o", color="w", markerfacecolor="#0ea5e9", markersize=9, lw=0, label="Robot Start"),
        ]
        ax.legend(handles=legend_items, loc="upper right", facecolor="#1e293b", edgecolor="#334155", labelcolor="white", fontsize=9)
        ax.set_xlim(-rw/2 - 0.8, rw/2 + 0.8); ax.set_ylim(-rh/2 - 0.8, rh/2 + 0.8)
        ax.set_aspect("equal"); ax.grid(True, color="#1e293b", lw=0.6); ax.tick_params(colors="#94a3b8")
        ax.set_title(f"Realistic Classroom: 16 Desks + {len(placed_chairs)} Jittered Chairs (4-Leg Dot LiDAR) [seed-{seed}-96c]", color="white", fontsize=13, pad=12)
        plt.tight_layout()
        plt.savefig(render_png, dpi=160, facecolor="#0f172a")
        print(f"Saved {render_png}")


if __name__ == "__main__":
    DST_ROOT.mkdir(parents=True, exist_ok=True)
    build_fixture(730001, render_png="/tmp/real_classroom_96chairs_730001.png")
    build_fixture(730005)
    build_fixture(730010)
