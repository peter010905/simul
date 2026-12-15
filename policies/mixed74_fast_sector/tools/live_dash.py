#!/usr/bin/env python3
"""Live auto-refreshing web dashboard for Fast-Sector 10-Seed Gazebo evaluation."""
import csv
import json
import math
import pathlib
import time
import xml.etree.ElementTree as ET
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

EVAL_DIR = pathlib.Path("/home/ubuntu/fast_sector_sim_eval")
FIX_DIR = pathlib.Path("/home/ubuntu/mixed73-suite/fixtures")
FIX_96C_DIR = EVAL_DIR / "fixtures_96chairs"
_SDF_CACHE = {}


def load_sdf_geometry(fix_path):
    key = str(fix_path)
    if key in _SDF_CACHE:
        return _SDF_CACHE[key]
    sdf_p = fix_path / "world" / "osp_studio.sdf"
    boxes = []
    if sdf_p.exists():
        try:
            root = ET.fromstring(sdf_p.read_text())
            def parse_pose(el):
                if el is None or not el.text:
                    return 0.0, 0.0, 0.0
                v = [float(x) for x in el.text.split()]
                return v[0], v[1], (v[5] if len(v) > 5 else 0.0)
            for m in root.iter("model"):
                mname = m.attrib.get("name", "")
                if mname not in ("slam_room", "demo_furniture", "chair_clusters"):
                    continue
                mx, my, myaw = parse_pose(m.find("pose"))
                c, s = math.cos(myaw), math.sin(myaw)
                for vis in m.iter("visual"):
                    vname = vis.attrib.get("name", "")
                    b = vis.find(".//box/size")
                    if b is None or not b.text:
                        continue
                    sz = [float(x) for x in b.text.split()]
                    vx, vy, vyaw = parse_pose(vis.find("pose"))
                    wx = mx + c * vx - s * vy
                    wy = my + s * vx + c * vy
                    wyaw = myaw + vyaw
                    if mname == "slam_room":
                        boxes.append(dict(kind="wall", x=round(wx, 3), y=round(wy, 3), w=round(sz[0], 3), h=round(sz[1], 3), yaw=round(wyaw, 3)))
                    elif mname == "demo_furniture" and "_top_" in vname:
                        boxes.append(dict(kind="desk", x=round(wx, 3), y=round(wy, 3), w=round(sz[0], 3), h=round(sz[1], 3), yaw=round(wyaw, 3)))
                    elif mname == "chair_clusters" and ("seat" in vname or sz[0] >= 0.25 or sz[1] >= 0.25):
                        boxes.append(dict(kind="chairs", x=round(wx, 3), y=round(wy, 3), w=round(sz[0], 3), h=round(sz[1], 3), yaw=round(wyaw, 3)))
        except Exception:
            pass
    _SDF_CACHE[key] = boxes
    return boxes


def list_runs():
    runs = []
    if not EVAL_DIR.exists():
        return runs
    for p in sorted(EVAL_DIR.iterdir(), key=lambda x: x.stat().st_mtime, reverse=True):
        if not p.is_dir() or not p.name.startswith("seed-"):
            continue
        parts = p.name.split("-")
        try:
            seed = int(parts[1])
        except (IndexError, ValueError):
            seed = 0
        score_p = p / "score.json"
        head_p = p / "headings.csv"
        disc_p = p / "native" / "discrete360.jsonl"
        mtime = p.stat().st_mtime
        if head_p.exists():
            mtime = max(mtime, head_p.stat().st_mtime)
        if disc_p.exists():
            mtime = max(mtime, disc_p.stat().st_mtime)

        status = "PENDING"
        elapsed = 0.0
        reg = {}
        bumps = 0
        path_m = 0.0
        strict_pass = None
        max_err_cm = None
        cov = None
        red = None
        targeted = None
        guards = 0
        stage = None

        if score_p.exists() and score_p.stat().st_size > 10:
            try:
                s = json.loads(score_p.read_text())
                strict_pass = bool(s.get("strict_pass"))
                status = "PASS" if strict_pass else "FAIL"
                elapsed = float(s.get("elapsed_sim_s") or 0.0)
                reg = s.get("registered_s") or {}
                bumps = int(s.get("bumper_events") or 0)
                path_m = float(s.get("path_m") or 0.0)
                errs = list((s.get("saved_errors_m") or {}).values())
                if errs:
                    max_err_cm = round(max(errs) * 100.0, 2)
            except Exception:
                pass
        elif head_p.exists():
            status = "RUNNING" if (time.time() - mtime) < 25 else "FINISHED"
            try:
                lines = head_p.read_text().splitlines()
                if len(lines) > 1:
                    elapsed = float(lines[-1].split(",")[0])
            except Exception:
                pass

        if disc_p.exists():
            try:
                lines = [l for l in disc_p.read_text().splitlines() if l.strip()]
                if lines:
                    last = json.loads(lines[-1])
                    cov = last.get("surface_coverage_ratio")
                    red = last.get("redundant_observation_ratio")
                    targeted = last.get("targeted_scan_ratio")
                    guards = last.get("guards", 0)
                    stage = last.get("stage")
                    if elapsed == 0.0 and last.get("elapsed"):
                        elapsed = float(last["elapsed"])
            except Exception:
                pass

        # Parse live registered markers from mission targets.json if running
        if status == "RUNNING":
            for cand in (p / "native" / "markers.json", p / "native" / "targets.json"):
                if cand.exists():
                    try:
                        data = json.loads(cand.read_text())
                        if isinstance(data, dict):
                            reg = data
                    except Exception:
                        pass

        runs.append(dict(
            name=p.name,
            seed=seed,
            status=status,
            strict_pass=strict_pass,
            elapsed_s=round(elapsed, 1),
            registered=reg,
            found=len(reg),
            bumps=bumps,
            path_m=round(path_m, 1),
            max_err_cm=max_err_cm,
            cov_pct=round(cov * 100.0, 1) if cov is not None else None,
            red_pct=round(red * 100.0, 1) if red is not None else None,
            targeted_pct=round(targeted * 100.0, 1) if targeted is not None else None,
            guards=guards,
            stage=stage,
            updated_ago_s=round(max(0.0, time.time() - mtime), 1),
        ))
    return runs


def run_detail(name):
    p = EVAL_DIR / name
    if not p.exists() or not p.is_dir():
        return {"error": "not found"}
    parts = name.split("-")
    seed = int(parts[1]) if len(parts) > 1 and parts[1].isdigit() else 0
    if "96c" in name and (FIX_96C_DIR / f"seed-{seed}-96c").exists():
        fix_path = FIX_96C_DIR / f"seed-{seed}-96c"
    else:
        fix_path = FIX_DIR / f"seed-{seed}"
    scene_p = fix_path / "scene.json"
    scene = json.loads(scene_p.read_text()) if scene_p.exists() else {}

    trail = []
    head_p = p / "headings.csv"
    if head_p.exists():
        try:
            with head_p.open() as f:
                rows = list(csv.DictReader(f))
            step = max(1, len(rows) // 450)
            for r in rows[::step]:
                trail.append([
                    round(float(r["x"]), 3),
                    round(float(r["y"]), 3),
                    round(float(r["yaw_rad"]), 3),
                    round(float(r["elapsed_sim_s"]), 1),
                ])
            if rows:
                r = rows[-1]
                trail.append([
                    round(float(r["x"]), 3),
                    round(float(r["y"]), 3),
                    round(float(r["yaw_rad"]), 3),
                    round(float(r["elapsed_sim_s"]), 1),
                ])
        except Exception:
            pass

    disc = []
    disc_p = p / "native" / "discrete360.jsonl"
    if disc_p.exists():
        try:
            lines = [l for l in disc_p.read_text().splitlines() if l.strip()]
            for l in lines[-40:]:
                disc.append(json.loads(l))
        except Exception:
            pass

    score = {}
    score_p = p / "score.json"
    if score_p.exists() and score_p.stat().st_size > 10:
        try:
            score = json.loads(score_p.read_text())
        except Exception:
            pass

    targets = []
    for t in scene.get("targets", []):
        pos = t.get("position", t.get("xyz", [t.get("x", 0), t.get("y", 0)]))
        targets.append(dict(
            id=t.get("id", t.get("marker_id")),
            x=float(pos[0]),
            y=float(pos[1]),
        ))
    boxes = list(load_sdf_geometry(fix_path))
    for o in scene.get("obstacles", []):
        if isinstance(o, dict) and o.get("x") is not None:
            boxes.append(dict(
                kind="movable",
                x=float(o["x"]),
                y=float(o["y"]),
                w=float(o.get("sx", 0.6)),
                h=float(o.get("sy", 0.6)),
                yaw=float(o.get("yaw", 0.0) or 0.0),
                label=str(o.get("name", "")).replace("movable_", "M"),
            ))
    for c in scene.get("wall_clutter", []):
        if isinstance(c, dict) and c.get("x") is not None:
            s_ = float(c.get("size", 0.35))
            boxes.append(dict(kind="clutter", x=float(c["x"]), y=float(c["y"]), w=s_, h=s_, yaw=0.0))

    log_tail = []
    log_p = p / "launch.log"
    if log_p.exists():
        try:
            lines = [l for l in log_p.read_text(errors="ignore").splitlines() if "[mission-" in l]
            log_tail = lines[-20:]
        except Exception:
            pass

    return dict(
        name=name,
        seed=seed,
        room_size=scene.get("room_size"),
        targets=targets,
        boxes=boxes,
        trail=trail,
        disc_tail=disc[-15:],
        score=score,
        log_tail=log_tail,
    )


HTML = r"""<!doctype html>
<html lang="ko">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Mixed .74s Fast-Sector · 실시간 시뮬 대시보드</title>
<style>
  body { margin:0; font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif; background:#0f172a; color:#e2e8f0; }
  header { padding:14px 22px; background:#1e293b; border-bottom:1px solid #334155; display:flex; justify-content:space-between; align-items:center; }
  h1 { margin:0; font-size:18px; color:#f8fafc; }
  .sub { font-size:12px; color:#94a3b8; }
  .grid { display:grid; grid-template-columns: 470px 1fr; gap:16px; padding:16px; }
  .card { background:#1e293b; border:1px solid #334155; border-radius:10px; padding:14px; }
  table { width:100%; border-collapse:collapse; font-size:12px; }
  th, td { padding:6px 8px; border-bottom:1px solid #334155; text-align:left; }
  tr.run-row { cursor:pointer; }
  tr.run-row:hover { background:#334155; }
  tr.active { background:#1d4ed8 !important; }
  .badge { padding:2px 7px; border-radius:999px; font-weight:600; font-size:11px; }
  .RUNNING { background:#0284c7; color:#fff; }
  .PASS { background:#16a34a; color:#fff; }
  .FAIL { background:#dc2626; color:#fff; }
  .PENDING, .FINISHED { background:#475569; color:#e2e8f0; }
  canvas { width:100%; height:460px; background:#0b1220; border-radius:8px; border:1px solid #334155; display:block; }
  pre { background:#0b1220; border:1px solid #334155; border-radius:8px; padding:10px; font-size:11px; max-height:220px; overflow:auto; color:#cbd5e1; }
  .kpis { display:flex; gap:10px; flex-wrap:wrap; margin-bottom:10px; font-size:13px; }
  .kpi { background:#0f172a; padding:6px 10px; border-radius:6px; border:1px solid #334155; }
</style>
</head>
<body>
<header>
  <div>
    <h1>Mixed v1.5.2.74s · Fast-Sector 실시간 시뮬 대시보드</h1>
    <div class="sub">2초 자동 갱신 · 640×480 @ 10fps (실물 대비 보수 조건) · 10-Seed 벤치마크</div>
  </div>
  <div id="clock" class="sub">loading...</div>
</header>
<div class="grid">
  <div class="card">
    <h3 style="margin-top:0">실행 목록 (클릭하여 실시간 궤적 보기)</h3>
    <table>
      <thead><tr><th>Run</th><th>상태</th><th>시간</th><th>마커</th><th>범퍼</th><th>커버</th><th>중복</th></tr></thead>
      <tbody id="runs-body"></tbody>
    </table>
  </div>
  <div class="card">
    <div class="kpis" id="kpis"></div>
    <canvas id="map" width="900" height="520"></canvas>
    <h4 style="margin:12px 0 6px">최근 미션 로그</h4>
    <pre id="logs">waiting...</pre>
  </div>
</div>
<script>
let selectedRun = null;

async function refresh() {
  try {
    const res = await fetch('/api/runs');
    const runs = await res.json();
    document.getElementById('clock').textContent = '갱신: ' + new Date().toLocaleTimeString();
    const running = runs.find(r => r.status === 'RUNNING');
    if (!selectedRun && runs.length) {
      selectedRun = running ? running.name : runs[0].name;
    }
    const tbody = document.getElementById('runs-body');
    tbody.innerHTML = '';
    for (const r of runs) {
      const tr = document.createElement('tr');
      tr.className = 'run-row' + (r.name === selectedRun ? ' active' : '');
      tr.onclick = () => { selectedRun = r.name; refresh(); };
      tr.innerHTML =
        '<td><b>' + r.name + '</b></td>' +
        '<td><span class="badge ' + r.status + '">' + r.status + '</span></td>' +
        '<td>' + r.elapsed_s + 's</td>' +
        '<td>' + r.found + '/3</td>' +
        '<td>' + r.bumps + '</td>' +
        '<td>' + (r.cov_pct !== null ? r.cov_pct + '%' : '-') + '</td>' +
        '<td>' + (r.red_pct !== null ? r.red_pct + '%' : '-') + '</td>';
      tbody.appendChild(tr);
    }
    if (selectedRun) {
      const dres = await fetch('/api/run?name=' + encodeURIComponent(selectedRun));
      const d = await dres.json();
      renderDetail(d, runs.find(x => x.name === selectedRun));
    }
  } catch (e) {
    console.error(e);
  }
}

function renderDetail(d, summary) {
  const kpis = document.getElementById('kpis');
  const last = d.trail && d.trail.length ? d.trail[d.trail.length - 1] : null;
  const simT = last ? last[3] : (summary ? summary.elapsed_s : 0);
  kpis.innerHTML =
    '<div class="kpi"><b>Run:</b> ' + d.name + '</div>' +
    '<div class="kpi"><b>Sim Time:</b> ' + simT + 's</div>' +
    '<div class="kpi"><b>Coverage:</b> ' + (summary && summary.cov_pct !== null ? summary.cov_pct + '%' : '-') + '</div>' +
    '<div class="kpi"><b>Targeted Scan:</b> ' + (summary && summary.targeted_pct !== null ? summary.targeted_pct + '%' : '-') + '</div>' +
    '<div class="kpi"><b>Guards:</b> ' + (summary ? summary.guards : '-') + ' (Stage ' + (summary ? summary.stage : '-') + ')</div>' +
    '<div class="kpi"><b>Error:</b> ' + (summary && summary.max_err_cm !== null ? summary.max_err_cm + 'cm' : '-') + '</div>';
  document.getElementById('logs').textContent = (d.log_tail || []).join('\n') || 'no mission logs yet';
  drawMap(d);
}

function drawMap(d) {
  const c = document.getElementById('map');
  const ctx = c.getContext('2d');
  ctx.clearRect(0, 0, c.width, c.height);
  const pts = [];
  for (const t of (d.trail || [])) pts.push([t[0], t[1]]);
  for (const m of (d.targets || [])) pts.push([m.x, m.y]);
  for (const b of (d.boxes || [])) pts.push([b.x, b.y]);
  if (!pts.length) {
    ctx.fillStyle = '#94a3b8';
    ctx.font = '16px sans-serif';
    ctx.fillText('Gazebo 시뮬레이션 초기화 중...', 30, 50);
    return;
  }
  let minX = Math.min(...pts.map(p => p[0])) - 1.2;
  let maxX = Math.max(...pts.map(p => p[0])) + 1.2;
  let minY = Math.min(...pts.map(p => p[1])) - 1.2;
  let maxY = Math.max(...pts.map(p => p[1])) + 1.2;
  const pad = 30;
  const scale = Math.min((c.width - 2*pad) / Math.max(1, maxX - minX), (c.height - 2*pad) / Math.max(1, maxY - minY));
  const sx = x => pad + (x - minX) * scale;
  const sy = y => c.height - pad - (y - minY) * scale;

  ctx.strokeStyle = '#1e293b';
  ctx.lineWidth = 1;
  for (let gx = Math.floor(minX); gx <= Math.ceil(maxX); gx++) {
    ctx.beginPath(); ctx.moveTo(sx(gx), 0); ctx.lineTo(sx(gx), c.height); ctx.stroke();
  }
  for (let gy = Math.floor(minY); gy <= Math.ceil(maxY); gy++) {
    ctx.beginPath(); ctx.moveTo(0, sy(gy)); ctx.lineTo(c.width, sy(gy)); ctx.stroke();
  }

  for (const b of (d.boxes || [])) {
    ctx.save();
    ctx.translate(sx(b.x), sy(b.y));
    ctx.rotate(-b.yaw);
    if (b.kind === 'wall') {
      ctx.fillStyle = 'rgba(148,163,184,0.80)';
      ctx.strokeStyle = '#cbd5e1';
    } else if (b.kind === 'desk') {
      ctx.fillStyle = 'rgba(71,85,105,0.55)';
      ctx.strokeStyle = '#94a3b8';
    } else if (b.kind === 'chairs') {
      ctx.fillStyle = 'rgba(245,158,11,0.60)';
      ctx.strokeStyle = '#fde68a';
    } else if (b.kind === 'movable') {
      ctx.fillStyle = 'rgba(168,85,247,0.80)';
      ctx.strokeStyle = '#f3e8ff';
    } else if (b.kind === 'clutter') {
      ctx.fillStyle = 'rgba(251,113,133,0.75)';
      ctx.strokeStyle = '#ffe4e6';
    } else {
      ctx.fillStyle = 'rgba(148,163,184,0.35)';
      ctx.strokeStyle = '#64748b';
    }
    const rw = Math.max(3, b.w * scale), rh = Math.max(3, b.h * scale);
    ctx.fillRect(-rw/2, -rh/2, rw, rh);
    ctx.strokeRect(-rw/2, -rh/2, rw, rh);
    if (b.label) {
      ctx.fillStyle = '#ffffff';
      ctx.font = 'bold 10px sans-serif';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(b.label, 0, 0);
    }
    ctx.restore();
  }

  const tr = d.trail || [];
  if (tr.length > 1) {
    ctx.strokeStyle = '#38bdf8';
    ctx.lineWidth = 2.2;
    ctx.beginPath();
    ctx.moveTo(sx(tr[0][0]), sy(tr[0][1]));
    for (let i = 1; i < tr.length; i++) ctx.lineTo(sx(tr[i][0]), sy(tr[i][1]));
    ctx.stroke();
  }

  if (tr.length) {
    const cur = tr[tr.length - 1];
    const rx = sx(cur[0]), ry = sy(cur[1]), yaw = cur[2];
    const fov = 64 * Math.PI / 180;
    const rad = 3.0 * scale;
    ctx.fillStyle = 'rgba(56,189,248,0.16)';
    ctx.beginPath();
    ctx.moveTo(rx, ry);
    ctx.arc(rx, ry, rad, -yaw - fov/2, -yaw + fov/2);
    ctx.closePath();
    ctx.fill();
    ctx.fillStyle = '#0ea5e9';
    ctx.beginPath();
    ctx.arc(rx, ry, 7, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(rx, ry);
    ctx.lineTo(rx + Math.cos(yaw)*18, ry - Math.sin(yaw)*18);
    ctx.stroke();
  }

  const reg = (d.score && d.score.registered_s) || {};
  for (const m of (d.targets || [])) {
    const ok = String(m.id) in reg;
    ctx.fillStyle = ok ? '#22c55e' : '#ef4444';
    ctx.beginPath();
    ctx.arc(sx(m.x), sy(m.y), 8, 0, Math.PI * 2);
    ctx.fill();
    ctx.fillStyle = '#ffffff';
    ctx.font = 'bold 12px sans-serif';
    ctx.fillText('ID ' + m.id, sx(m.x) + 10, sy(m.y) + 4);
  }
}

refresh();
setInterval(refresh, 2000);
</script>
</body>
</html>
"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        return

    def _send(self, code, body, ctype="application/json"):
        data = body.encode("utf-8") if isinstance(body, str) else body
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        u = urlparse(self.path)
        if u.path in ("/", "/index.html"):
            return self._send(200, HTML, "text/html; charset=utf-8")
        if u.path == "/api/runs":
            return self._send(200, json.dumps(list_runs()))
        if u.path == "/api/run":
            qs = parse_qs(u.query)
            name = (qs.get("name") or [""])[0]
            return self._send(200, json.dumps(run_detail(name)))
        self._send(404, "not found", "text/plain")


if __name__ == "__main__":
    srv = ThreadingHTTPServer(("0.0.0.0", 8788), Handler)
    print("Fast-Sector Live Dashboard listening on http://192.168.252.2:8788/", flush=True)
    srv.serve_forever()
