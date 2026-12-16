"""Offline scoring of a frozen recording. No simulator or playback side effects."""

import csv
import numpy as np

from streaming import Track


def rmse(errors):
    valid = errors[np.isfinite(errors)]
    return float(np.sqrt(np.mean(valid**2))) if valid.size else None


def predictions(frames, time, altitude, lead=5.0):
    """Compare stored engine frames with the first actual sample at/after lead."""
    checks = []
    for f in frames:
        target = f["received"] + lead
        i = np.searchsorted(time, target - 1e-8)
        if i >= len(time) or time[i] > target + .5:
            continue
        if f["t"][0] <= time[i] <= f["t"][-1]:
            estimate = np.interp(time[i], f["t"], f["h"])
            checks.append((time[i], altitude[i] - estimate))
    return np.asarray(checks).reshape(-1, 2).T


class Comparison:
    def __init__(self, ref, rows, mode="Reference"):
        track = Track(ref)
        for row in rows:
            track.add(row)
        self.time, x, y, self.alt = np.asarray(track.points).T
        self.mode = mode
        self.events = track.events
        self.recovery = track.recovery
        truth = ref.get("_truth")
        if mode == "Synthetic truth":
            self.clock = truth.t
            xyz = truth.xyz
        else:
            curve = ref["baseline"] if mode == "Project" else ref
            self.clock = np.asarray(curve["t"])
            xyz = np.array([curve[k] for k in ("x", "y", "h")])
        self.expected = xyz[2]
        a, b, self.match = [
            np.interp(self.time, self.clock, series, left=np.nan, right=np.nan)
            for series in xyz
        ]
        self.error = self.alt - self.match
        self.xy = np.hypot(x - a, y - b)
        self.valid = np.isfinite(self.error)
        self.forecast_t, self.forecast_error = predictions(
            ref.get("frames", []), self.time, self.alt
        )
        dt = np.diff(self.time)
        breaks = dt > 2
        if truth is not None:
            breaks |= np.diff(truth.indices) > 1
        self.gaps = np.flatnonzero(breaks) + 1
        self.delivery = 100 * len(rows) / len(truth.t) if truth is not None else None
        self.stats = [
            ("Altitude RMSE", rmse(self.error), "m"),
            ("Horizontal RMSE", rmse(self.xy), "m"),
            ("Altitude bias", np.mean(self.error[self.valid]) if self.valid.any() else None, "m"),
            ("Engine +5 s RMSE", rmse(self.forecast_error), "m"),
            ("Delivery", self.delivery, "%"),
        ]
        self.summary = []
        if self.valid.any():
            t = self.time[self.valid]
            measured = self.alt[self.valid]
            expected = self.match[self.valid]
            self.summary.extend([
                ("Peak altitude · m", measured.max(), expected.max()),
                ("Peak time · s", t[measured.argmax()], t[expected.argmax()]),
            ])
            if self.recovery is not None:
                # Compare mean descent over identical received intervals.
                use = (self.time[:-1] >= self.recovery) & ~breaks & self.valid[1:] & self.valid[:-1]
                if use.any():
                    def descent(values):
                        return -np.diff(values)[use].sum() / dt[use].sum()
                    self.summary.append(("Recovery sink · m/s", descent(self.alt), descent(self.match)))

    def save(self, path):
        with open(path, "w", newline="", encoding="utf-8") as stream:
            out = csv.writer(stream)
            out.writerow(["elapsed_s", "received_m", self.mode + "_m", "alt_error_m", "xy_distance_m"])
            for row in zip(self.time, self.alt, self.match, self.error, self.xy):
                out.writerow([v if np.isfinite(v) else "" for v in row])
