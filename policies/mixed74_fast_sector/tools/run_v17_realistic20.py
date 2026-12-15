#!/usr/bin/env python3
"""Run unified v17 on all 20 unseen realistic classroom seeds, saving 50Hz trajectory.csv for every seed."""
import json
import os
import pathlib
import signal
import shutil
import subprocess
import time

SEEDS = [
    # Hardest / previously failed or slow seeds first for immediate signal
    730044, 730051, 730017, 730042, 730056, 730026,
    # Remaining 14 realistic unseen seeds (east/west chair walls + open)
    730019, 730020, 730024, 730027, 730032, 730035,
    730036, 730040, 730043, 730048, 730049, 730050,
    730052, 730057,
]
WS = pathlib.Path("/home/ubuntu/mixed74_fast_sector_ws")
FIX_ROOT = pathlib.Path("/home/ubuntu/mixed73-suite/fixtures")
EVAL_DIR = pathlib.Path("/home/ubuntu/fast_sector_sim_eval")
TRIAL = EVAL_DIR / "trial_640.sh"
SUMMARY = EVAL_DIR / "summary_v17_realistic20.json"
LOGFILE = EVAL_DIR / "run_v17_realistic20.log"
TRAJ_DIR = EVAL_DIR / "v17_realistic20_traj"
TRAJ_DIR.mkdir(parents=True, exist_ok=True)
if LOGFILE.exists():
    LOGFILE.unlink()


def log(msg):
    print(msg, flush=True)
    with LOGFILE.open("a") as f:
        f.write(msg + "\n")


def cleanup_sim_procs():
    keep = {os.getpid(), os.getppid(), 1}
    out = subprocess.check_output(["ps", "-eo", "pid,user,args"], text=True)
    kws = ("/opt/ros/jazzy", "gz sim", "ruby ", "ros_gz", "turtlebot4", "irobot_create",
           "osp_mission", "slam_toolbox", "controller_server", "planner_server", "bt_navigator", "observer.py")
    for line in out.splitlines()[1:]:
        parts = line.strip().split(None, 2)
        if len(parts) < 3:
            continue
        pid, user, cmd = int(parts[0]), parts[1], parts[2]
        if user != "ubuntu" or pid in keep:
            continue
        if "robot_board.py" in cmd or "sim_dash.py" in cmd or "run_v17" in cmd:
            continue
        if any(k in cmd for k in kws):
            try:
                os.kill(pid, signal.SIGKILL)
            except OSError:
                pass
    time.sleep(2)


v16d_map = {}
v16d_path = EVAL_DIR / "summary_v16d_realistic20.json"
if v16d_path.exists():
    for r in json.loads(v16d_path.read_text()):
        v16d_map[r["seed"]] = r

results = []
for idx, seed in enumerate(SEEDS, 1):
    fix = FIX_ROOT / ("seed-%d" % seed)
    out_dir = EVAL_DIR / ("seed-%d-v17-r20" % seed)
    metrics = None
    diag = {}
    for attempt in (1, 2, 3):
        if out_dir.exists():
            shutil.rmtree(out_dir, ignore_errors=True)
        t0 = time.monotonic()
        proc = subprocess.run(
            [str(TRIAL), str(fix), str(WS), str(out_dir), "174"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        wall_s = time.monotonic() - t0
        mpath = out_dir / "metrics.json"
        if mpath.exists() and mpath.stat().st_size > 10:
            metrics = json.loads(mpath.read_text())
            lpath = out_dir / "launch.log"
            ltxt = lpath.read_text(errors="ignore") if lpath.exists() else ""
            dpath = out_dir / "native" / "discrete360.jsonl"
            dlines = dpath.read_text(errors="ignore").splitlines() if dpath.exists() else []
            last_d = json.loads(dlines[-1]) if dlines else {}
            diag = dict(
                wall_s=round(wall_s, 1),
                backup_escapes=ltxt.count("executing scan-checked"),
                recovery_clears=ltxt.count("Guard recovery clearing"),
                no_progress_cancels=ltxt.count("guard_no_progress"),
                action_timeouts=ltxt.count("Cancel nav: action_timeout"),
                guard_goals=len(dlines),
                full_360=last_d.get("full_360_scans"),
                partial_scans=last_d.get("partial_scans"),
                skipped_scans=last_d.get("skipped_scans"),
                total_deg=last_d.get("total_commanded_deg"),
            )
            # Save lightweight trajectory.csv + metrics.json for EVERY seed (~400KB each)
            sdir = TRAJ_DIR / ("seed-%d" % seed)
            sdir.mkdir(exist_ok=True)
            shutil.copy2(mpath, sdir / "metrics.json")
            tcsv = out_dir / "trajectory.csv"
            if tcsv.exists():
                shutil.copy2(tcsv, sdir / "trajectory.csv")
            if not metrics.get("strict_success") or int(metrics.get("bumper_events", 0)) > 0 or float(metrics.get("elapsed_sim_s", 0)) > 350:
                if dpath.exists():
                    shutil.copy2(dpath, sdir / "discrete360.jsonl")
                mlines = [ln for ln in ltxt.splitlines() if "[mission" in ln and "KeepoutFilter" not in ln]
                (sdir / "mission_only.log").write_text("\n".join(mlines[-300:]) + "\n")
            break
        log("[%02d/%d] seed=%d attempt %d no metrics (rc=%d, wall=%.0fs), cleaning & retrying..." % (
            idx, len(SEEDS), seed, attempt, proc.returncode, wall_s
        ))
        cleanup_sim_procs()
        time.sleep(3)

    if metrics is not None:
        errs = metrics.get("marker_position_errors_m") or {}
        det = metrics.get("last_detector_status") or {}
        row = dict(
            seed=seed,
            strict_success=bool(metrics.get("strict_success")),
            reason=metrics.get("reason"),
            elapsed_sim_s=round(float(metrics.get("elapsed_sim_s", 0.0)), 1),
            stationary_time_s=round(float(metrics.get("stationary_time_s", 0.0)), 1),
            bumper_events=int(metrics.get("bumper_events", 0)),
            path_length_m=round(float(metrics.get("path_length_m", 0.0)), 1),
            max_error_cm=round(max(errs.values()) * 100.0, 1) if errs else None,
            unexpected_ids=metrics.get("unexpected_ids") or [],
            inconsistent=int(det.get("inconsistent", 0)),
            found_ids=metrics.get("final_ids") or [],
            **diag,
        )
    else:
        row = dict(seed=seed, strict_success=False, reason="infra_no_metrics")

    results.append(row)
    SUMMARY.write_text(json.dumps(results, indent=2) + "\n")
    if out_dir.exists():
        shutil.rmtree(out_dir, ignore_errors=True)

    passes = [r for r in results if r.get("strict_success")]
    avg_t = sum(r["elapsed_sim_s"] for r in passes) / len(passes) if passes else 0.0
    avg_p = sum(r["path_length_m"] for r in passes) / len(passes) if passes else 0.0
    total_bumps = sum(r.get("bumper_events") or 0 for r in results)
    old = v16d_map.get(seed, {})
    log(
        "[%02d/%d] seed=%d pass=%-5s t=%5ss path=%5sm bumps=%s g=%2s f360=%s rec=%s bak=%s err=%scm (v16d:%s %ss/%sm) | cum:%d/%d avg=%.1fs (%.2fm) path=%.1fm bumps=%d"
        % (
            idx, len(SEEDS), seed, row.get("strict_success"),
            row.get("elapsed_sim_s"), row.get("path_length_m"), row.get("bumper_events"),
            row.get("guard_goals"), row.get("full_360"), row.get("recovery_clears"),
            row.get("backup_escapes"), row.get("max_error_cm"),
            "OK" if old.get("strict_success") else "TO", old.get("elapsed_sim_s"), old.get("path_length_m"),
            len(passes), len(results), avg_t, avg_t / 60.0, avg_p, total_bumps,
        )
    )

passes = [r for r in results if r.get("strict_success")]
times = [r["elapsed_sim_s"] for r in passes]
paths = [r["path_length_m"] for r in passes]
stats = [r["stationary_time_s"] for r in passes]
bumps = sum(r.get("bumper_events") or 0 for r in results)
log("=== v17 UNIFIED REALISTIC 20-SEED BENCHMARK COMPLETE ===")
if times:
    log(
        "FINAL v17 realistic-20: %d/%d strict_pass, bumps=%d, avg_t=%.1fs (%.2fm), min=%.1fs, max=%.1fs, avg_path=%.1fm, avg_stat=%.1fs"
        % (len(passes), len(results), bumps, sum(times)/len(times), sum(times)/len(times)/60.0,
           min(times), max(times), sum(paths)/len(paths), sum(stats)/len(stats))
    )
