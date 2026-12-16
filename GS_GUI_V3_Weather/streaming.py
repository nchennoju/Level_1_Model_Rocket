"""Causal telemetry and reference-conditioned playback. No Qt dependency."""

import csv
import itertools
import json
import math
from pathlib import Path

import numpy as np


def number(row, *keys):
    for key in keys:
        if row.get(key) not in (None, ""):
            v = float(row[key])
            if not math.isfinite(v):
                raise ValueError(f"Invalid {key}")
            return v
    return None


def decode(row):
    if not isinstance(row, dict):
        raise TypeError("Expected one JSON object per line")
    t = number(row, "ts", "time")
    h = number(row, "alt_m_raw", "alt_m", "alt_rel_m")
    if t is None or h is None:
        raise ValueError("Expected ts or time (seconds) and alt_m (relative metres)")
    out = {"ts": t, "alt_m": h}
    for key in ("lat", "lon", "roll", "pitch", "yaw", "east_m", "north_m"):
        out[key] = number(row, key + "_raw", key)
    lat, lon = out["lat"], out["lon"]
    if (
        lat is None
        or lon is None
        or abs(lat) > 90
        or abs(lon) > 180
        or (lat == lon == 0)
    ):
        out["lat"] = out["lon"] = None
    for k in ("phase", "event"):
        out[k] = str(row.get(k) or "").strip()[:64]
    return out


def read_file(path):
    with Path(path).open(encoding="utf-8-sig", newline="") as f:
        if Path(path).suffix.lower() == ".json":
            doc = json.load(f)
            return read_session(doc)
        return checked_rows(None, csv.DictReader(f))


def read_session(doc):
    if doc.get("format") != "overlay-1":
        raise ValueError("Unrecognized session")
    rows = doc["samples"]
    ref = doc["reference"]
    ref["original_source"] = str(doc.get("source", "SESSION"))[:32]
    validate(ref)
    if "baseline" in ref:
        validate(ref["baseline"])
    ref["history"] = int(doc.get("history", 5))
    ref["horizon"] = int(doc.get("horizon", 20))
    ref["frames"] = doc.get("frames", [])
    options = doc.get("dispersion", {})
    for key in ("altitude_mode", "attitude_mode"):
        mode = options.get(key, 0)
        if type(mode) is not int or mode not in (0, 1, 2):
            raise ValueError("Invalid display mode")
    for key, limit in (
        ("seed", 2**32),
        ("gust", 30),
        ("wind", 30),
        ("tolerance", 50),
    ):
        if key in options and not 0 <= float(options[key]) <= limit:
            raise ValueError("Invalid simulation options")
    from instruments_sim import profile

    if doc.get("sensors") is not None:
        ref["sensors"] = profile(doc["sensors"])
    else:
        ref.pop("sensors", None)
    ref["dispersion"] = options
    last = -1
    for frame in ref["frames"]:
        validate(frame)
        if not 0 <= frame["sample"] <= frame["received"] or frame["received"] < last:
            raise ValueError("Invalid replay clock")
        last = frame["received"]
    ref, rows = checked_rows(ref, rows)
    ref.pop("_truth", None)
    if doc.get("truth") is not None:
        from truth import Truth

        ref["_truth"] = Truth(doc["truth"], rows)
    return ref, rows


def checked_rows(ref, rows):
    result = [decode(r) for r in rows]
    if not result or any(b["ts"] <= a["ts"] for a, b in itertools.pairwise(result)):
        raise ValueError("Need samples with strictly increasing timestamps")
    return ref, result


def validate(ref):
    if any(
        not isinstance(v, (float, int)) for k in ("t", "h", "x", "y") for v in ref[k]
    ):
        raise ValueError("Invalid reference values")
    for when, kind, name in ref.get("events", []):
        if (
            not math.isfinite(when)
            or not isinstance(kind, str)
            or not isinstance(name, str)
        ):
            raise ValueError("Invalid reference event")
    for key in ("t", "h", "x", "y"):
        arr = np.asarray(ref[key], float)
        if (
            arr.ndim != 1
            or len(arr) != len(ref["t"])
            or len(arr) < 2
            or not np.isfinite(arr).all()
        ):
            raise ValueError("Invalid reference series")
    if np.any(np.diff(ref["t"]) < 0) or ref["t"][-1] <= 0:
        raise ValueError("Invalid reference clock")


def generated(ref, seed=34, noise=0.35):
    """Rehearsal source with delayed clock and independent sensor noise."""
    rng = np.random.default_rng(seed)
    events = iter(ref.get("events", []))
    event = next(events, None)
    phase = ""
    end = ref["t"][-1] * 1.04
    ticks = np.arange(0, end, 0.1)
    for t in np.append(ticks[ticks < end], end):
        u = t / 1.04
        messages = []
        while event and event[0] <= u + 1e-6:
            _, phase, name = event
            messages.append((phase + " " + name).strip())
            event = next(events, None)
        h, x, y = [float(np.interp(u, ref["t"], ref[k])) for k in ("h", "x", "y")]
        yield decode(
            {
                "ts": t,
                "alt_m": 1.02 * h + rng.normal(0, noise),
                "east_m": x,
                "north_m": y,
                "event": " / ".join(messages),
                "phase": phase,
            }
        )


class Track:
    def __init__(self, ref):
        validate(ref)
        self.ref = ref
        self.t = np.array(ref["t"], float)
        self.xyz = np.array([ref[k] for k in ("x", "y", "h")], float)
        self.origin = None
        self.rows = []
        self.points = []
        self.events = []
        self.phase = "Unknown"
        self.start = 0
        self.recovery = None

    def add(self, row):
        ts = row["ts"]
        if self.rows and ts <= self.rows[-1]["ts"]:
            raise ValueError("Duplicate or out-of-order timestamp")
        t = ts - self.rows[0]["ts"] if self.rows else 0.0
        lat, lon = row["lat"], row["lon"]
        x, y = row["east_m"], row["north_m"]
        if x is None or y is None:
            x = y = np.nan
            if lat is not None:
                if self.origin is None:
                    self.origin = lat, lon
                a, b = self.origin
                x = 111195 * ((lon - b + 180) % 360 - 180) * math.cos(math.radians(a))
                y = 111195 * (lat - a)
        gap = self.rows and ts - self.rows[-1]["ts"] > 2
        phase = row["phase"]
        changed = phase and phase != self.phase
        if changed:
            self.phase = phase
        if row["event"].upper() in (
            "LANDED",
            "GROUND_HIT",
            "SIMULATION_END",
            "RECOVERY_DEVICE_DEPLOYMENT",
            "MAIN DEPLOYED",
            "DROGUE DEPLOYED",
            "CHUTE DEPLOYED",
        ):
            self.phase = row["event"].upper()
        if gap or changed or row["event"]:
            self.start = len(self.rows)
            self.events.append(
                (
                    t,
                    ("Gap  /  " if gap else "")
                    + (row["event"] or phase or "Signal resumed"),
                )
            )
        if self.recovery is None and any(
            (
                phase.upper() == k
                or row["event"].upper() == k
                or row["event"].upper().startswith(k + " ")
            )
            for k in (
                "RECOVERY_DEVICE_DEPLOYMENT",
                "DROGUE DEPLOYED",
                "MAIN DEPLOYED",
                "CHUTE DEPLOYED",
            )
        ):
            self.recovery = t
        self.rows.append(row)
        self.points.append((t, x, y, row["alt_m"]))

    def state(self, window):
        if not self.points or self.phase.upper() in (
            "LANDED",
            "GROUND_HIT",
            "SIMULATION_END",
        ):
            return None
        t, x, y, h = self.points[-1]
        i = len(self.points) - 1
        while i > self.start and self.points[i - 1][0] >= t - window:
            i -= 1
        a = np.asarray(self.points[i:])
        if len(a) < 3 or t - a[0, 0] < 0.15 or h <= 0:
            return None

        def rate(k):
            values = a[:, k]
            if not np.isfinite(values).all():
                return None
            # Fit a local quadratic only when the interval is sufficiently populated.
            dt = a[:, 0] - t
            return float(np.polyfit(dt, values, 2 if len(a) >= 8 else 1)[-2])

        return {
            "t": t,
            "h": h,
            "x": x if np.isfinite(x) else None,
            "y": y if np.isfinite(y) else None,
            "vx": rate(1),
            "vy": rate(2),
            "vz": rate(3),
            "recovery": self.recovery is not None,
        }

    def estimate(self, window, horizon):
        """Fit a local clock to the simulation. Propagate its remaining increments
        from the newest measurement. No access to queued telemetry."""
        if not self.points or self.phase.upper() in (
            "LANDED",
            "GROUND_HIT",
            "SIMULATION_END",
        ):
            return None
        t = self.points[-1][0]
        i = len(self.points) - 1
        while i > self.start and self.points[i - 1][0] >= t - window:
            i -= 1
        a = np.asarray(self.points[i:])
        if len(a) < 3 or t - a[0, 0] < 0.15:
            return None
        anchor = 0.0
        epoch = 0.0
        if self.recovery is not None:
            anchors = [
                s
                for s, k, _ in self.ref.get("events", [])
                if k == "RECOVERY_DEVICE_DEPLOYMENT"
            ]
            if not anchors:
                return None
            anchor = anchors[0]
            epoch = self.recovery
        # Robust clock fit, constrained to the current reference segment.
        rates = np.linspace(0.8, 1.2, 81)
        clocks = anchor + (a[:: max(1, len(a) // 100), 0] - epoch)[:, None] * rates
        heights = a[:: max(1, len(a) // 100), 3, None]
        costs = np.median(abs(np.interp(clocks, self.t, self.xyz[2]) - heights), axis=0)
        rate = rates[(costs + abs(rates - 1) * 0.5).argmin()]
        now = anchor + (t - epoch) * rate
        duration = min(horizon, (self.t[-1] - now) / rate)
        if duration <= 0:
            return None
        dt = np.linspace(0, duration, 160)
        path = np.array([np.interp(now + rate * dt, self.t, v) for v in self.xyz])
        from dispersion import align

        align(path, a[-1, 1:])
        end = np.flatnonzero(path[2, 1:] <= 0)
        n = end[0] + 2 if len(end) else len(dt)
        path[2] = np.maximum(0, path[2])
        return t + dt[:n], path[:, :n]
