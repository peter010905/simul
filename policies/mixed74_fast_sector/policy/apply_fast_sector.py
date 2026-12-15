#!/usr/bin/env python3
"""Stage the .74s Fast Sector Scan physical policy on top of mixed74_physical_fix_ws."""
import argparse
import hashlib
import json
from pathlib import Path
import py_compile
import shutil
import tempfile

HERE = Path(__file__).resolve().parent
VERSION = '1.5.2.74s-fast-sector-v17b'
MODULES = ('discrete360.py', 'guard_geometry.py', 'guard_runtime.py', 'guard_hybrid.py', 'landmark_reacquisition.py')


def patch_detector(path: Path) -> list[str]:
    """Apply foreground LiDAR sanity filter and close-range re-anchoring for drifted confirmed landmarks."""
    if not path.is_file():
        return []
    text = path.read_text()
    changes = []

    if "if apparent_size_m < 0.08:" in text:
        text = text.replace("if apparent_size_m < 0.08:", "if apparent_size_m < 0.045:", 1)
        changes.append('lower foreground LiDAR apparent_size_m threshold 0.08 -> 0.045m for 8-12cm markers')
    if "apparent_size_m" not in text:
        old = "                        xyz = self.lidar_point(ray,frame,stamp)\n                        source = 'lidar'"
        new = (
            "                        xyz = self.lidar_point(ray,frame,stamp)\n"
            "                        if xyz is not None and getattr(self, 'k', None) is not None and self.k[0, 0] > 1.:\n"
            "                            apparent_size_m = float(edges.max()) * float(np.linalg.norm(xyz)) / float(self.k[0, 0])\n"
            "                            if apparent_size_m < 0.045:\n"
            "                                xyz = None\n"
            "                        source = 'lidar'"
        )
        if old in text:
            assert text.count(old) == 1
            text = text.replace(old, new, 1)
            changes.append('reject foreground low-obstacle LiDAR hits when apparent marker edge < 0.08m')

    if "close_range=close_base_xy is not None" not in text:
        old_block = (
            "                    history=self.observations.setdefault(ident,[])\n"
            "                    if not hasattr(self,'confirmation_guard'):self.confirmation_guard=ObservationConsensus()\n"
            "                    verdict=self.confirmation_guard.update(ident,history,stamp.nanoseconds,pos,float(edges.min()),self.p('confirmations'))\n"
            "                    if verdict in ('inconsistent','invalid'):self.reject(ident,'inconsistent');continue\n"
            "                    if verdict=='duplicate':continue\n"
            "                    if verdict=='recovered':\n"
            "                        event=self.confirmation_guard.last_recovery\n"
            "                        self.diagnostics.setdefault('seed_reacquisitions',[]).append(event)\n"
            "                        recovered=len(event['readable_consensus'])\n"
            "                        self.diagnostics['accepted']+=recovered-1\n"
            "                        detail['accepted']=detail.get('accepted',0)+recovered-1\n"
            "                    accepted_quads[ident]=c\n"
            "                    self.diagnostics['accepted']+=1\n"
            "                    detail['accepted']=detail.get('accepted',0)+1\n"
            "                    # Register a decoded print on the first direct range measurement.\n"
            "                    # Use the base centre at exposure time, including the camera offset.\n"
            "                    close_base_xy = None\n"
            "                    if source in ('lidar', 'depth'):\n"
            "                        try:\n"
            "                            base_tf = self.tf.lookup_transform(self.p('base_frame'), frame, stamp)\n"
            "                            base_point = do_transform_point(point, base_tf).point\n"
            "                            if math.hypot(base_point.x, base_point.y) <= 1.5:\n"
            "                                close_base_xy = [base_point.x, base_point.y]\n"
            "                                self.close_read_ids.add(ident)\n"
            "                        except Exception as exc:\n"
            "                            self.get_logger().debug(f'Close read transform unavailable: {exc}')"
        )
        new_block = (
            "                    # Compute sensor-relative close range before consensus so confirmed\n"
            "                    # landmarks can re-anchor on tight close-range direct range after SLAM drift.\n"
            "                    close_base_xy = None\n"
            "                    if source in ('lidar', 'depth'):\n"
            "                        try:\n"
            "                            base_tf = self.tf.lookup_transform(self.p('base_frame'), frame, stamp)\n"
            "                            base_point = do_transform_point(point, base_tf).point\n"
            "                            if math.hypot(base_point.x, base_point.y) <= 1.5:\n"
            "                                close_base_xy = [base_point.x, base_point.y]\n"
            "                        except Exception as exc:\n"
            "                            self.get_logger().debug(f'Close read transform unavailable: {exc}')\n"
            "                    history=self.observations.setdefault(ident,[])\n"
            "                    if not hasattr(self,'confirmation_guard'):self.confirmation_guard=ObservationConsensus()\n"
            "                    verdict=self.confirmation_guard.update(ident,history,stamp.nanoseconds,pos,float(edges.min()),self.p('confirmations'),close_range=close_base_xy is not None)\n"
            "                    if verdict in ('inconsistent','invalid'):self.reject(ident,'inconsistent');continue\n"
            "                    if verdict=='duplicate':continue\n"
            "                    if verdict=='recovered':\n"
            "                        event=self.confirmation_guard.last_recovery\n"
            "                        self.diagnostics.setdefault('seed_reacquisitions',[]).append(event)\n"
            "                        recovered=len(event['readable_consensus'])\n"
            "                        self.diagnostics['accepted']+=recovered-1\n"
            "                        detail['accepted']=detail.get('accepted',0)+recovered-1\n"
            "                    accepted_quads[ident]=c\n"
            "                    self.diagnostics['accepted']+=1\n"
            "                    detail['accepted']=detail.get('accepted',0)+1\n"
            "                    if close_base_xy is not None:\n"
            "                        self.close_read_ids.add(ident)"
        )
        assert old_block in text, "Expected detector confirmation_guard block not found"
        assert text.count(old_block) == 1
        text = text.replace(old_block, new_block, 1)
        changes.append('compute close_base_xy before consensus and allow strict close-range re-anchoring')

    if changes:
        path.write_text(text)
    return changes


def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def patch_hardware_launch(path: Path) -> list[str]:
    if not path.is_file():
        return []
    text = path.read_text()
    changes = []
    old_vel = "nav_config['behavior_server']['ros__parameters']['max_rotational_vel'] = 0.80"
    new_vel = "nav_config['behavior_server']['ros__parameters']['max_rotational_vel'] = float(value('scan_rotational_vel'))"
    if old_vel in text:
        assert text.count(old_vel) == 1
        text = text.replace(old_vel, new_vel, 1)
        changes.append('set behavior_server max_rotational_vel from scan_rotational_vel (default 0.45 rad/s)')

    if "'scan_rotational_vel':" not in text:
        for old_end in (
            "'camera_profile':'720p'}",
            "'forward_045':'false'}",
            "'floor_info_topic':'oakd/rgb/preview/camera_info'}",
        ):
            if old_end in text:
                assert text.count(old_end) == 1
                text = text.replace(old_end, old_end[:-1] + ",'scan_rotational_vel':'0.45'}", 1)
                changes.append('add scan_rotational_vel:=0.45 launch arg')
                break
        else:
            # Fallback: inject right before closing brace of defaults dict in generate_launch_description
            import re
            m = re.search(r"(defaults=\{.*?)(\})", text, re.S)
            if m:
                text = text[:m.end(1)] + ",'scan_rotational_vel':'0.45'" + text[m.end(1):]
                changes.append('add scan_rotational_vel:=0.45 launch arg')
    path.write_text(text)
    return changes



def patch_nav2_profile(path: Path) -> list[str]:
    """Raise RegulatedPurePursuit open-corridor speed 0.25 -> 0.36 m/s (cost/curvature slowdown stays active)."""
    if not path.is_file():
        return []
    import yaml
    cfg = yaml.safe_load(path.read_text())
    changes = []
    fp = cfg.get('controller_server', {}).get('ros__parameters', {}).get('FollowPath', {})
    if fp.get('plugin') == 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController':
        if fp.get('desired_linear_vel', 0) < 0.36:
            fp['desired_linear_vel'] = 0.36
            changes.append('desired_linear_vel: 0.25 -> 0.36 m/s')
        if fp.get('max_lookahead_dist', 0) < 0.75:
            fp['max_lookahead_dist'] = 0.75
            changes.append('max_lookahead_dist: 0.60 -> 0.75 m')
        if fp.get('rotate_to_heading_angular_vel', 0) < 0.65:
            fp['rotate_to_heading_angular_vel'] = 0.65
            changes.append('rotate_to_heading_angular_vel: 0.50 -> 0.65 rad/s')
    vs = cfg.get('velocity_smoother', {}).get('ros__parameters', {})
    mv = vs.get('max_velocity')
    if isinstance(mv, list) and len(mv) == 3:
        if mv[0] < 0.36 or mv[2] < 0.65:
            mv[0] = max(float(mv[0]), 0.36)
            mv[2] = max(float(mv[2]), 0.65)
            changes.append('velocity_smoother max_velocity -> [0.36, 0.0, 0.65]')
    if changes:
        path.write_text(yaml.safe_dump(cfg, sort_keys=False))
    return changes


def apply_to_workspace(workspace: Path) -> dict:
    pkg = workspace / 'src/osp_mission'
    py_dir = pkg / 'osp_mission'
    launch_dir = pkg / 'launch'
    if not (py_dir / 'mission.py').is_file():
        raise FileNotFoundError(f'Not an osp_mission workspace: {workspace}')

    report = {'version': VERSION, 'workspace': str(workspace), 'copied': [], 'patched': {}}
    touched = []
    for mod in MODULES:
        dst = py_dir / mod
        shutil.copy2(HERE / mod, dst)
        report['copied'].append(str(dst.relative_to(workspace)))
        touched.append(dst)

    for launch_name in ('hardware72.launch.py', 'robot.launch.py'):
        target_launch = launch_dir / launch_name
        if target_launch.is_file():
            report['patched'][launch_name] = patch_hardware_launch(target_launch)
            touched.append(target_launch)

    det_file = py_dir / 'detector.py'
    if det_file.is_file():
        report['patched']['detector.py'] = patch_detector(det_file)
        touched.append(det_file)

    nav2_file = workspace / 'frozen-config/nav2_hardware_profile.yaml'
    if nav2_file.is_file():
        report['patched']['nav2_hardware_profile.yaml'] = patch_nav2_profile(nav2_file)

    for py_file in touched:
        py_compile.compile(str(py_file), doraise=True)

    report['hashes'] = {str(p.relative_to(workspace)): sha256_file(p) for p in touched}
    (workspace / 'fast_sector_manifest.json').write_text(json.dumps(report, indent=2) + '\n')
    return report


def stage_copy(parent: Path, output: Path) -> dict:
    parent, output = parent.resolve(), output.resolve()
    if output.exists() or parent in output.parents:
        raise ValueError(f'Output must be a new non-nested sibling directory: {output}')
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as scratch:
        work = Path(scratch) / 'stage'
        work.mkdir()
        for entry in parent.iterdir():
            if entry.name in ('src', 'frozen-config'):
                shutil.copytree(
                    entry, work / entry.name,
                    ignore=shutil.ignore_patterns('__pycache__', '.pytest_cache'),
                )
            elif entry.is_file() and entry.suffix in ('.json', '.yaml'):
                shutil.copy2(entry, work / entry.name)
        report = apply_to_workspace(work)
        work.rename(output)
    report['workspace'] = str(output)
    (output / 'fast_sector_manifest.json').write_text(json.dumps(report, indent=2) + '\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('output', type=Path, nargs='?')
    parser.add_argument('--in-place', action='store_true')
    args = parser.parse_args()
    if args.in_place:
        report = apply_to_workspace(args.source.resolve())
    else:
        if args.output is None:
            parser.error('Provide output workspace path or --in-place')
        report = stage_copy(args.source, args.output)
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
