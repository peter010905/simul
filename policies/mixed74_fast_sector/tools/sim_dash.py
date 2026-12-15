#!/usr/bin/env python3
"""Live ROS 2 web dashboard for tb4_3d_desks16_sim (Map + 100+ Chairs + Trajectory + Live 3D Camera)."""
import base64
import json
import math
import os
import pathlib
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray

SIM_DIR = pathlib.Path("/home/ubuntu/tb4_3d_desks16_sim")
sys.path.insert(0, str(SIM_DIR))
import desks16_layout as dl

STATE = {
    "lock": threading.Lock(),
    "map": None,
    "gt_pose": None,
    "gt_trail": [],
    "targets": [],
    "status": {},
    "camera_jpg": None,
    "camera_ts": 0.0,
    "layout_mtime": 0.0,
    "scene_geom": None,
}


def load_scene_geom():
    layout_path = SIM_DIR / "active_layout.json"
    if not layout_path.exists():
        return None
    mtime = layout_path.stat().st_mtime
    if STATE["scene_geom"] is not None and mtime == STATE["layout_mtime"]:
        return STATE["scene_geom"]
    try:
        scene = dl.read_scene()
        layout = json.loads(layout_path.read_text())
        walls, desks, wall_chairs = [], [], []
        for b in scene.values():
            if b.kind in ("벽", "금지 벽"):
                walls.append(dict(x=round(b.x, 3), y=round(b.y, 3), w=round(b.w, 3), d=round(b.d, 3), yaw=round(b.yaw, 3)))
            elif b.kind == "책상판":
                desks.append(dict(x=round(b.x, 3), y=round(b.y, 3), w=round(b.w, 3), d=round(b.d, 3), yaw=round(b.yaw, 3)))
            elif b.kind == "의자" and "seat" in b.key:
                wall_chairs.append(dict(x=round(b.x, 3), y=round(b.y, 3), w=0.44, d=0.44, yaw=round(b.yaw, 3)))
        boxes = [
            dict(id=bx["id"], x=round(bx["x"], 3), y=round(bx["y"], 3), w=round(bx["w"], 3), d=round(bx["d"], 3), yaw=round(bx.get("angle", 0.0), 3))
            for bx in layout.get("boxes", [])
        ]
        wall_chairs_layout = layout.get("wall_chairs")
        if wall_chairs_layout is not None:
            wall_chairs = [dict(x=ch["x"], y=ch["y"], w=0.44, d=0.44, yaw=ch["yaw"]) for ch in wall_chairs_layout]
        desk_chairs = [dict(x=ch["x"], y=ch["y"], w=0.44, d=0.44, yaw=ch["yaw"]) for ch in layout.get("chairs", [])]
        hosts = dict(scene)
        hosts.update((b.key, b) for b in map(dl.box_body, layout.get("boxes", [])))
        gt_markers = []
        for m in layout.get("markers", []):
            h = hosts.get(m["host"])
            if h is not None:
                mx, my, _, myaw = dl.marker_pose(h, m)
                gt_markers.append(dict(id=m["id"], x=round(mx, 3), y=round(my, 3), yaw=round(myaw, 3), size=round(m["size"], 3)))
        geom = dict(
            seed=layout.get("seed"),
            start=layout.get("start"),
            walls=walls,
            desks=desks,
            wall_chairs=wall_chairs,
            desk_chairs=desk_chairs,
            boxes=boxes,
            gt_markers=gt_markers,
        )
        STATE["scene_geom"] = geom
        STATE["layout_mtime"] = mtime
        STATE["gt_trail"] = []
        return geom
    except Exception as exc:
        print(f"[sim_dash] layout load error: {exc}", flush=True)
        return None


class DashNode(Node):
    def __init__(self):
        super().__init__("tb4_desks16_live_dash")
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, map_qos)
        self.create_subscription(TFMessage, "/_internal/sim_ground_truth_pose", self.on_gt_pose, qos_profile_sensor_data)
        self.create_subscription(MarkerArray, "/targets", self.on_targets, 10)
        self.create_subscription(String, "/mission/status", self.on_status, 10)
        self.create_subscription(Image, "/oakd/rgb/preview/image_raw", self.on_image, qos_profile_sensor_data)
        self._last_img_wall = 0.0

    def on_map(self, msg: OccupancyGrid):
        w, h = msg.info.width, msg.info.height
        if w <= 0 or h <= 0:
            return
        arr = np.asarray(msg.data, dtype=np.int8).reshape((h, w))
        img = np.full((h, w, 3), (48, 36, 30), dtype=np.uint8)
        img[arr == 0] = (238, 234, 228)
        img[arr > 50] = (80, 90, 245)
        img = np.flipud(img)
        ok, buf = cv2.imencode(".png", img)
        if not ok:
            return
        with STATE["lock"]:
            STATE["map"] = dict(
                width=w, height=h, res=float(msg.info.resolution),
                ox=float(msg.info.origin.position.x), oy=float(msg.info.origin.position.y),
                png_b64=base64.b64encode(buf.tobytes()).decode("ascii"),
            )

    def on_gt_pose(self, msg: TFMessage):
        for tf in msg.transforms:
            if tf.child_frame_id == "turtlebot4" and tf.header.frame_id != "turtlebot4":
                t = tf.transform.translation
                q = tf.transform.rotation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                with STATE["lock"]:
                    STATE["gt_pose"] = [round(t.x, 3), round(t.y, 3), round(yaw, 3)]
                    trail = STATE["gt_trail"]
                    if not trail or math.hypot(t.x - trail[-1][0], t.y - trail[-1][1]) >= 0.08:
                        trail.append([round(t.x, 3), round(t.y, 3)])
                        if len(trail) > 6000:
                            del trail[:500]
                break

    def on_targets(self, msg: MarkerArray):
        pts = []
        for m in msg.markers:
            if m.ns == "point":
                pts.append(dict(id=int(m.id), x=round(m.pose.position.x, 3), y=round(m.pose.position.y, 3)))
        with STATE["lock"]:
            STATE["targets"] = pts

    def on_status(self, msg: String):
        try:
            data = json.loads(msg.data)
            with STATE["lock"]:
                STATE["status"] = data
        except Exception:
            pass

    def on_image(self, msg: Image):
        now = time.monotonic()
        if now - self._last_img_wall < 0.20:
            return
        self._last_img_wall = now
        try:
            enc = msg.encoding.lower()
            arr = np.frombuffer(msg.data, dtype=np.uint8)
            if enc in ("rgb8", "bgr8"):
                img = arr.reshape((msg.height, msg.width, 3))
                if enc == "rgb8":
                    img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            else:
                return
            ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            if ok:
                with STATE["lock"]:
                    STATE["camera_jpg"] = buf.tobytes()
                    STATE["camera_ts"] = time.time()
        except Exception:
            pass


HTML = """<!doctype html>
<html lang="ko"><head><meta charset="utf-8"><title>TB4 3D Classroom Live Sim Dashboard</title>
<style>
  body { margin:0; font-family:-apple-system,system-ui,sans-serif; background:#0f141e; color:#e6edf3; }
  header { padding:12px 20px; background:#161d2b; border-bottom:1px solid #263146; display:flex; justify-content:space-between; align-items:center; }
  h1 { margin:0; font-size:17px; }
  .pill { background:#1f2a3d; padding:4px 10px; border-radius:999px; font-size:12px; color:#93c5fd; }
  .grid { display:grid; grid-template-columns: 1.55fr 1fr; gap:14px; padding:14px; height:calc(100vh - 56px); box-sizing:border-box; }
  .card { background:#161d2b; border:1px solid #263146; border-radius:12px; padding:12px; display:flex; flex-direction:column; overflow:hidden; }
  .card h2 { margin:0 0 8px 0; font-size:14px; color:#9fb3c8; display:flex; justify-content:space-between; }
  canvas { width:100%; height:100%; background:#0b1018; border-radius:8px; }
  #cam { width:100%; border-radius:8px; background:#000; aspect-ratio:848/480; object-fit:contain; }
  .stats { display:grid; grid-template-columns:repeat(2,1fr); gap:8px; margin-top:10px; font-size:13px; }
  .stat { background:#0f1623; border:1px solid #233047; border-radius:8px; padding:8px 10px; }
  .stat b { display:block; font-size:11px; color:#8ba0b8; margin-bottom:2px; }
  .legend { font-size:11px; color:#9fb3c8; display:flex; gap:12px; flex-wrap:wrap; margin-top:6px; }
  .dot { display:inline-block; width:10px; height:10px; border-radius:2px; margin-right:4px; vertical-align:middle; }
</style></head><body>
<header>
  <h1>TB4 3D 실사 교실 시뮬레이션 · Mixed v1.5.2.74s v11 Live Dashboard</h1>
  <span class="pill" id="hdr">연결 대기중...</span>
</header>
<div class="grid">
  <div class="card">
    <h2><span>교실 2D 맵 + 의자/책상/상자 + 실시간 궤적</span><span id="chairInfo">-</span></h2>
    <canvas id="mapCanvas" width="1100" height="680"></canvas>
    <div class="legend">
      <span><i class="dot" style="background:#d4a373"></i>책상 (16)</span>
      <span><i class="dot" style="background:#60a5fa"></i>랜덤 의자 (~100)</span>
      <span><i class="dot" style="background:#f59e0b"></i>랜덤 상자</span>
      <span><i class="dot" style="background:#ef4444"></i>정답 마커</span>
      <span><i class="dot" style="background:#22c55e"></i>로봇 궤적 / 접근완료</span>
    </div>
  </div>
  <div class="card">
    <h2><span>실시간 3D OAK-D 카메라 (848×480)</span><span id="camTs">-</span></h2>
    <img id="cam" src="/camera.jpg" alt="camera"/>
    <div class="stats">
      <div class="stat"><b>미션 상태 / 경과</b><span id="stState">-</span></div>
      <div class="stat"><b>충돌 횟수</b><span id="stColl">-</span></div>
      <div class="stat"><b>정답 마커 ID</b><span id="stGt">-</span></div>
      <div class="stat"><b>접근 완료 (verified)</b><span id="stVer">-</span></div>
      <div class="stat" style="grid-column:span 2"><b>현재 동작 / 목표</b><span id="stAction">-</span></div>
    </div>
  </div>
</div>
<script>
const canvas = document.getElementById('mapCanvas');
const ctx = canvas.getContext('2d');

function drawRect(x, y, w, d, yaw, fill, stroke, toPx, scale) {
  const [px, py] = toPx(x, y);
  ctx.save();
  ctx.translate(px, py);
  ctx.rotate(-yaw);
  ctx.fillStyle = fill;
  ctx.fillRect(-w*scale/2, -d*scale/2, w*scale, d*scale);
  if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = 1; ctx.strokeRect(-w*scale/2, -d*scale/2, w*scale, d*scale); }
  ctx.restore();
}

function render(d) {
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  const g = d.geom;
  const minX = -10.8, maxX = 10.8, minY = -6.5, maxY = 6.5;
  const scale = Math.min(canvas.width / (maxX - minX), canvas.height / (maxY - minY));
  const ox = (canvas.width - (maxX - minX) * scale) / 2;
  const oy = (canvas.height - (maxY - minY) * scale) / 2;
  const toPx = (x, y) => [ox + (x - minX) * scale, oy + (maxY - y) * scale];

  if (g) {
    for (const w of g.walls) drawRect(w.x, w.y, w.w, w.d, w.yaw, '#475569', null, toPx, scale);
    for (const dk of g.desks) drawRect(dk.x, dk.y, dk.w, dk.d, dk.yaw, 'rgba(212,163,115,0.65)', '#d4a373', toPx, scale);
    for (const ch of g.wall_chairs) drawRect(ch.x, ch.y, ch.w, ch.d, ch.yaw, 'rgba(148,163,184,0.6)', null, toPx, scale);
    for (const ch of g.desk_chairs) drawRect(ch.x, ch.y, ch.w, ch.d, ch.yaw, 'rgba(96,165,250,0.75)', '#93c5fd', toPx, scale);
    for (const bx of g.boxes) drawRect(bx.x, bx.y, bx.w, bx.d, bx.yaw, 'rgba(245,158,11,0.8)', '#fef08a', toPx, scale);

    const verSet = new Set((d.status?.approached_ids || d.status?.approach?.verified_ids || []).map(Number));
    for (const m of g.gt_markers) {
      const [mx, my] = toPx(m.x, m.y);
      const verified = verSet.has(m.id);
      ctx.beginPath(); ctx.arc(mx, my, 8, 0, Math.PI*2);
      ctx.fillStyle = verified ? '#22c55e' : '#ef4444'; ctx.fill();
      ctx.strokeStyle = '#fff'; ctx.lineWidth = 2; ctx.stroke();
      ctx.fillStyle = '#fff'; ctx.font = 'bold 12px sans-serif';
      ctx.fillText('ID ' + m.id + (verified ? ' ✓' : ''), mx + 10, my + 4);
    }
    document.getElementById('chairInfo').textContent =
      `seed=${g.seed ?? '-'} · 벽 의자 ${g.wall_chairs.length}개 · 상자 ${g.boxes.length}개`;
    document.getElementById('stGt').textContent = g.gt_markers.map(m => `${m.id} (${Math.round(m.size*100)}cm)`).join(', ');
  }

  if (d.gt_trail && d.gt_trail.length > 1) {
    ctx.beginPath();
    d.gt_trail.forEach((p, i) => {
      const [px, py] = toPx(p[0], p[1]);
      if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    });
    ctx.strokeStyle = '#22c55e'; ctx.lineWidth = 3; ctx.stroke();
  }
  if (d.gt_pose) {
    const [rx, ry] = toPx(d.gt_pose[0], d.gt_pose[1]);
    const yaw = d.gt_pose[2];
    ctx.beginPath(); ctx.arc(rx, ry, 7, 0, Math.PI*2);
    ctx.fillStyle = '#38bdf8'; ctx.fill(); ctx.strokeStyle = '#fff'; ctx.lineWidth = 2; ctx.stroke();
    ctx.beginPath(); ctx.moveTo(rx, ry);
    ctx.lineTo(rx + Math.cos(yaw)*18, ry - Math.sin(yaw)*18);
    ctx.strokeStyle = '#facc15'; ctx.lineWidth = 3; ctx.stroke();
  }

  const st = d.status || {};
  const sec = st.elapsed_seconds != null ? Number(st.elapsed_seconds) : (st.elapsed_s != null ? Number(st.elapsed_s) : null);
  let timeStr = '-';
  if (sec != null && isFinite(sec)) {
    const m = Math.floor(sec / 60);
    const s = Math.floor(sec % 60);
    timeStr = `${m}분 ${String(s).padStart(2, '0')}초 (${sec.toFixed(1)}s)`;
  }
  document.getElementById('hdr').textContent = `State: ${st.state || 'waiting'} · 경과 ${timeStr}`;
  document.getElementById('stState').textContent = `${st.state || '-'} · ${timeStr}`;
  document.getElementById('stColl').textContent = st.collisions != null ? st.collisions : '0';
  const ver = st.approached_ids || st.approach?.verified_ids || [];
  const det = st.targets ? Object.keys(st.targets) : [];
  document.getElementById('stVer').textContent = `확정 [${det.join(', ') || '-'}] / 접근완료 [${ver.join(', ') || '-'}]`;
  const act = st.active_action || st.termination_reason || st.readiness_reason || '-';
  document.getElementById('stAction').textContent = typeof act === 'string' ? act : JSON.stringify(act);
}

async function tick() {
  try {
    const r = await fetch('/api/state');
    const d = await r.json();
    render(d);
    document.getElementById('cam').src = '/camera.jpg?t=' + Date.now();
    if (d.camera_age_s != null) document.getElementById('camTs').textContent = `지연 ${d.camera_age_s.toFixed(1)}s`;
  } catch (e) {}
  setTimeout(tick, 400);
}
tick();
</script></body></html>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        return

    def do_GET(self):
        path = self.path.split("?")[0]
        if path == "/" or path == "/index.html":
            body = HTML.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif path == "/api/state":
            geom = load_scene_geom()
            with STATE["lock"]:
                payload = dict(
                    geom=geom,
                    gt_pose=STATE["gt_pose"],
                    gt_trail=STATE["gt_trail"],
                    targets=STATE["targets"],
                    status=STATE["status"],
                    camera_age_s=(time.time() - STATE["camera_ts"]) if STATE["camera_ts"] else None,
                )
            body = json.dumps(payload).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif path == "/camera.jpg":
            with STATE["lock"]:
                jpg = STATE["camera_jpg"]
            if jpg is None:
                self.send_response(204)
                self.end_headers()
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(jpg)))
            self.end_headers()
            self.wfile.write(jpg)
        else:
            self.send_response(404)
            self.end_headers()


def main():
    rclpy.init()
    node = DashNode()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    server = ThreadingHTTPServer(("0.0.0.0", 8788), Handler)
    print("[sim_dash] Listening on http://0.0.0.0:8788 (ROS_DOMAIN_ID=%s)" % os.getenv("ROS_DOMAIN_ID"), flush=True)
    try:
        server.serve_forever()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
