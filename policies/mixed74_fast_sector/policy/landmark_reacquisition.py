"""Recover an unconfirmed seed or re-anchor a drifted landmark on close direct range."""
import numpy as np


class ObservationConsensus:
    def __init__(self):
        self.pending = {}
        self.last_recovery = None

    def update(self, ident, history, stamp, point, pixels, minimum=3, *, close_range=False):
        if minimum < 3:
            raise ValueError("At least three readable frames are required")
        self.last_recovery = None
        point = np.asarray(point, dtype=float)
        if point.shape != (3,) or not np.isfinite(point).all() or not np.isfinite(pixels) or pixels < 18:
            self.pending.pop(ident, None)
            return "invalid"
        if history and stamp - history[-1][0] < 150_000_000:
            return "duplicate"
        anchor = np.median([r[1] for r in history], axis=0) if history else None
        consistent = anchor is None or np.linalg.norm(point - anchor) <= 0.5
        if consistent:
            history.append((stamp, point.copy()))
            del history[:-30]
            self.pending.pop(ident, None)
            return "accepted"

        confirmed = len(history) >= minimum
        if confirmed:
            # Distant or non-direct readings never move a confirmed landmark anchor.
            # Only tight close-range direct-range readings (<= 1.5 m in base_link,
            # >= 22 px, within 3.0 m of the stale anchor) may re-anchor after SLAM
            # drift or a noisy far-range initial lock.
            if not close_range or pixels < 22 or np.linalg.norm(point - anchor) > 3.0:
                return "inconsistent"
            needed = max(minimum + 1, 4)
            max_gap_ns = 1_500_000_000
            max_spread_m = 0.20
        else:
            needed = minimum
            max_gap_ns = 600_000_000
            max_spread_m = 0.25

        rows = self.pending.setdefault(ident, [])
        if rows and stamp <= rows[-1][0]:
            return "duplicate"
        if rows and (
            stamp - rows[-1][0] > max_gap_ns
            or max(np.linalg.norm(point - r[1]) for r in rows) > max_spread_m
        ):
            rows.clear()
        if not rows or stamp - rows[-1][0] >= 150_000_000:
            rows.append((stamp, point.copy(), float(pixels)))
        if len(rows) < needed:
            return "inconsistent"

        chosen = rows[-needed:]
        new_anchor = np.median([p for _, p, _ in chosen], axis=0)
        self.last_recovery = dict(
            id=int(ident),
            reason="confirmed_close_reanchor" if confirmed else "unconfirmed_seed_recovery",
            shift_m=float(np.linalg.norm(new_anchor - anchor)) if anchor is not None else 0.0,
            old_seed=[dict(stamp_ns=int(t), point=p.tolist()) for t, p in history],
            readable_consensus=[
                dict(stamp_ns=int(t), point=p.tolist(), min_edge_pixels=px)
                for t, p, px in chosen
            ],
        )
        history[:] = [(t, p.copy()) for t, p, _ in chosen]
        self.pending.pop(ident, None)
        return "recovered"
