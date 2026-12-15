"""State, continuous sector sweeps, and laser calculations for fast physical scanning."""
import math

import numpy as np

PARTIAL_MAX_SECTOR_RAD = math.radians(200)


class RegistrationHold:
    def __init__(self):
        self.ids = set()
        self.until = None

    @property
    def active(self):
        return bool(self.ids)

    def add(self, ids):
        if ids:
            self.ids.update(ids)
            self.until = None

    def tick(self, now, busy, nearby):
        if busy:
            self.until = None
            return
        self.ids.intersection_update(nearby)
        if self.ids:
            if self.until is None:
                self.until = now+.35
            if now >= self.until:
                self.ids.clear()
                self.until = None


class RecoveryWatch:
    def __init__(self):
        self.anchor = None
        self.last_progress = None
        self.failures = []
        self.consecutive_aborts = 0

    def reset_progress(self, now):
        self.last_progress = now
        self.consecutive_aborts = 0

    def observe(self, xy, now):
        if self.anchor is None or math.dist(xy, self.anchor) >= .20:
            self.anchor, self.last_progress = xy, now
            self.consecutive_aborts = 0

    def abort(self, goal):
        self.consecutive_aborts += 1
        if all(math.dist(goal, previous) >= .20 for previous in self.failures):
            self.failures.append(goal)

    def due(self, now):
        return (len(self.failures) >= 2 or
                self.consecutive_aborts >= 3 or
                self.last_progress is not None and now-self.last_progress >= 12.)


def plan_sector_turns(width, hfov, yaw_error=0., *, fps=10., startup=False):
    """Plan minimal continuous rotation segments for the unseen sector.

    Returns (scan_kind, turns, hold_s, min_frames):
      - 'skip':   0 unseen surfaces -> no rotation, immediate departure
      - 'single': unseen sector fits inside 1 HFOV -> optional tiny alignment + short hold
      - 'sector': unseen sector <= 200 deg -> move to nearer edge + 1 continuous sweep across
      - 'full':   startup or > 200 deg -> continuous 360 deg (2x180 at >6.5fps, 4x90 at <=6.5fps)
    """
    high_fps = fps > 6.5
    eff_hfov = .80 * hfov
    if not startup and width <= 1e-3:
        return 'skip', [], 0., 0

    if not startup and width <= eff_hfov:
        err = float(math.remainder(yaw_error, math.tau))
        turns = [err] if abs(err) > .12 else []
        return 'single', turns, (.20 if high_fps else .45), (1 if high_fps else 2)

    if not startup and width <= PARTIAL_MAX_SECTOR_RAD:
        half = max(0., (width - eff_hfov) / 2.) + .08
        left_edge = float(math.remainder(yaw_error + half, math.tau))
        right_edge = float(math.remainder(yaw_error - half, math.tau))
        span = 2. * half
        if abs(left_edge) <= abs(right_edge):
            turns = ([left_edge] if abs(left_edge) > .08 else []) + [-span]
        else:
            turns = ([right_edge] if abs(right_edge) > .08 else []) + [span]
        return 'sector', turns, (.12 if high_fps else .35), (1 if high_fps else 2)

    # Full 360° scan: at 10 fps (0.45 rad/s = 2.6 deg/frame), two smooth 180° arcs
    # eliminate 6-step stop-and-go overhead while avoiding 2*pi angle wrap bugs.
    if high_fps:
        return 'full', [math.pi, math.pi], .12, 1
    return 'full', [math.pi / 2.] * 4, .35, 2


class ScanSweep:
    def __init__(self):
        self.active = False
        self.failed = False
        self.kind = ''
        self.turns = []
        self.hold = .12
        self.need_frames = 1
        self.full_360_scans = 0
        self.partial_scans = 0
        self.skipped_scans = 0
        self.total_commanded_rad = 0.

    def metrics(self):
        total = self.full_360_scans + self.partial_scans + self.skipped_scans
        targeted = self.partial_scans + self.skipped_scans
        return dict(
            full_360_scans=self.full_360_scans,
            partial_scans=self.partial_scans,
            skipped_scans=self.skipped_scans,
            targeted_scan_ratio=round(targeted / total, 4) if total else 0.,
            total_commanded_deg=round(math.degrees(self.total_commanded_rad), 1),
        )

    def begin(self, now, fps, narrow=False, width=math.tau, hfov=math.radians(65), *, yaw_error=0., startup=False):
        self.active, self.failed = True, False
        self.fps = float(fps)
        # Preserve backwards compatibility if caller passes narrow=False on full sweep
        effective_width = width if (narrow or not startup) else math.tau
        if startup:
            effective_width = math.tau
        kind, turns, hold, need = plan_sector_turns(
            effective_width, hfov, yaw_error=yaw_error, fps=self.fps, startup=startup
        )
        self.kind = kind
        self.turns = list(turns)
        self.hold = hold
        self.need_frames = need
        self.total_commanded_rad += sum(abs(t) for t in self.turns)
        if kind == 'skip':
            self.skipped_scans += 1
        elif kind == 'full':
            self.full_360_scans += 1
        else:
            self.partial_scans += 1
        self.stop(now)

    def stop(self, now):
        self.since = now
        self.frames = 0
        self.waiting = False

    def frame(self, now):
        if self.active and not self.waiting and now >= self.since:
            self.frames += 1

    def turn_result(self, success, now):
        self.failed = not success
        self.stop(now)

    def step(self, now):
        if self.failed:
            self.active = False
            return 'failed', 0.
        if self.kind == 'skip':
            self.active = False
            return 'finish', 0.
        if self.waiting or now-self.since < self.hold:
            return 'hold', 0.
        if self.frames < self.need_frames:
            if now-self.since < self.hold+1.:
                return 'hold', 0.
            self.active = False
            return 'failed', 0.
        if self.turns:
            self.waiting = True
            return 'rotate', self.turns.pop(0)
        self.active = False
        return 'finish', 0.


def scan_vectors(scan, yaw):
    ranges = np.asarray(scan.ranges)
    if len(ranges) < 3 or not 0 < scan.angle_increment < .1:
        return np.array([]), np.array([])
    ranges = np.where(np.isposinf(ranges), scan.range_max, ranges)
    ranges = np.where(np.isfinite(ranges) & (ranges >= scan.range_min)
                      & (ranges <= scan.range_max), ranges, 0.)
    return scan.angle_min+scan.angle_increment*np.arange(len(ranges))+yaw, ranges


def clear_window(scan, yaw, center, distance):
    angles, ranges = scan_vectors(scan, yaw)
    sector = np.abs(np.remainder(angles-center+math.pi, math.tau)-math.pi) <= math.pi/12
    return (sector.sum() >= math.floor((math.pi/6)/scan.angle_increment)-1
            and bool(sector.any()) and bool((ranges[sector] >= distance).all())) if len(angles) else False


def open_heading(scan, yaw, min_dist=.75):
    angles, ranges = scan_vectors(scan, yaw)
    if not len(angles):
        return None
    good = ranges >= min_dist
    count = len(ranges)
    full = abs(count*scan.angle_increment-math.tau) <= 2*scan.angle_increment
    if full and good.all():
        return 0.
    doubled = np.tile(good, 2) if full else good
    boundaries = np.flatnonzero(np.diff(np.r_[False, doubled, False]))
    options = []
    required = math.ceil((math.pi/6)/scan.angle_increment)+1
    for start, stop in boundaries.reshape(-1, 2):
        if start >= count or stop-start < required:
            continue
        arc = min(count, stop-start)
        center = math.remainder(float(angles[(start+(arc-1)//2) % count]), math.tau)
        if clear_window(scan, yaw, center, min_dist):
            mid = (start+np.arange(arc)) % count
            options.append((arc, np.median(ranges[mid]), -abs(center), center))
    return max(options)[-1] if options else None
