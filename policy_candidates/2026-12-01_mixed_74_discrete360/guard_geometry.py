"""State and laser calculations shared by the guard runtime and regression tests."""
import math

import numpy as np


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

    def reset_progress(self, now):
        self.last_progress = now

    def observe(self, xy, now):
        if self.anchor is None or math.dist(xy, self.anchor) >= .20:
            self.anchor, self.last_progress = xy, now

    def abort(self, goal):
        if all(math.dist(goal, previous) >= .20 for previous in self.failures):
            self.failures.append(goal)

    def due(self, now):
        return (len(self.failures) >= 4 or
                self.last_progress is not None and now-self.last_progress >= 20.)


class ScanSweep:
    def __init__(self):
        self.active = False

    def begin(self, now, fps, narrow, width, hfov):
        self.active, self.failed = True, False
        self.fps = fps
        self.hold = .40 if fps <= 6.5 else .10
        if narrow:
            # A narrow cluster may still exceed the sensor's horizontal FOV.
            offset = max(0., (width-hfov)/2)+.04
            self.turns = [] if width <= hfov else [-offset, 2*offset]
            self.hold = 2.2 if not self.turns else .75
        else:
            self.turns = [math.tau/6]*6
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
        if self.waiting or now-self.since < self.hold:
            return 'hold', 0.
        need = (2 if self.fps <= 6.5 else 1)
        if self.frames < need:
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


def open_heading(scan, yaw):
    angles, ranges = scan_vectors(scan, yaw)
    if not len(angles):
        return None
    good = ranges >= .75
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
        if clear_window(scan, yaw, center, .75):
            mid = (start+np.arange(arc)) % count
            options.append((arc, np.median(ranges[mid]), -abs(center), center))
    return max(options)[-1] if options else None
