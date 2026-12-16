"""Synthetic measurements and packet reception for rehearsal only."""

import numpy as np

# key, label, default, minimum, maximum, suffix, explanation
FIELDS = (
    ("gps", "GPS σ", 1.5, 0, 50, " m", "Horizontal error per axis including correlated wander"),
    ("baro", "Alt σ", 0.35, 0, 20, " m", "Independent altitude noise"),
    ("drift", "Drift σ", 0.5, 0, 20, " m", "Long-term altitude bias with 30 s correlation"),
    ("loss", "Loss", 3, 0, 40, " %", "Target fraction lost after the first clock anchor"),
    ("burst", "Burst", 3, 1, 50, " pkt", "Mean consecutive losses. Set 1 for independent drops"),
)


def profile(values=None):
    if values is None:
        values = {}
    if not isinstance(values, dict):
        raise ValueError("Invalid sensor profile")
    out = {}
    for key, _, default, low, high, *_ in FIELDS:
        v = values.get(key, default)
        if type(v) not in (int, float) or not low <= v <= high:
            raise ValueError(f"Invalid simulation setting {key}")
        out[key] = v
    return out


def received(rows, seed, settings, stats):
    """Advance instruments even through a radio outage. Never retime a packet."""
    cfg = profile(settings)
    sensor = np.random.default_rng([seed, 2])
    radio = np.random.default_rng([seed, 3])
    p = cfg["loss"] / 100
    # Stationary loss fraction p, geometric burst lengths in the bad state.
    leave = 1 / cfg["burst"]
    enter = p * leave / (1 - p)
    lost = False
    state = np.zeros(3)
    tau = np.array([6., 6., 30.])
    previous = 0
    stats.update(sent=0, dropped=0)
    for i, row in enumerate(rows):
        dt = row["ts"] - previous
        previous = row["ts"]
        a = np.exp(-dt / tau)
        state = a * state + np.sqrt(1 - a * a) * sensor.normal(size=3)
        # 80% of stationary GPS error variance is slow wander.
        gps = cfg["gps"] * (2 * state[:2] + sensor.normal(size=2)) / np.sqrt(5)
        altitude = cfg["drift"] * state[2] + cfg["baro"] * sensor.normal()
        stats["sent"] += 1
        if i:
            chance = p if leave == 1 else (1 - leave if lost else enter)
            lost = radio.random() < chance
            if lost:
                stats["dropped"] += 1
                continue
        yield dict(row, east_m=row["east_m"] + float(gps[0]),
                   north_m=row["north_m"] + float(gps[1]),
                   alt_m=row["alt_m"] + float(altitude))
