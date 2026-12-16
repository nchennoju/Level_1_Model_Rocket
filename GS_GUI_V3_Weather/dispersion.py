"""Local visualization of sensitivity to uncertain horizontal drift.

Samples are variations on one forecast, not additional OpenRocket launches.
"""

import numpy as np


def rehearsal(ref, seed, gust, wind, tolerance, sensors=None, stats=None, truth=None):
    from instruments_sim import received

    def source():
        for row in drifted(ref, seed, gust, wind, tolerance):
            if truth is not None:
                truth.append([row["ts"], row["east_m"], row["north_m"], row["alt_m"]])
            yield row

    rows = source()
    yield from received(rows, seed, sensors, stats if stats is not None else {})


def drifted(ref, seed, gust, wind, tolerance):
    from streaming import generated

    rng = np.random.default_rng([seed, 1])
    bias = rng.normal(0, wind, 2)
    scale = max(0.2, 1 + rng.normal() * tolerance / 100)
    drift = np.zeros(2)
    turbulence = np.zeros(2)
    previous = 0.0
    for row in generated(ref, seed=seed + 1, noise=0):
        dt = row["ts"] - previous
        previous = row["ts"]
        decay = np.exp(-dt / 2)
        turbulence = decay * turbulence + np.sqrt(1 - decay**2) * rng.normal(0, gust, 2)
        drift += (bias + turbulence) * dt
        row["east_m"] = scale * row["east_m"] + float(drift[0])
        row["north_m"] = scale * row["north_m"] + float(drift[1])
        yield row


def cloud(forecast, seed, gust, wind, tolerance, count=500):
    """Endpoint perturbations with stationary OU gusts and 2 s correlation."""
    times, path = forecast
    duration = float(times[-1] - times[0])
    if duration <= 0 or not np.isfinite(path).all():
        return None
    rng = np.random.default_rng(seed)
    displacement = path[:2, -1] - path[:2, 0]
    # Each draw has a fixed wind bias and horizontal displacement error.
    bias = rng.standard_normal((count, 2)) * wind * duration
    error = rng.standard_normal((count, 1)) * tolerance / 100 * displacement
    # Exact variance of integrated stationary exponential covariance.
    tau = 2.0
    variance = 2 * tau * (duration + tau * np.expm1(-duration / tau))
    offsets = (
        bias
        + error
        + rng.standard_normal((count, 2)) * gust * np.sqrt(max(0, variance))
    )
    center = path[:2, -1]
    distance = np.linalg.norm(offsets, axis=1)
    radius = float(np.quantile(distance, 0.9, method="higher"))
    return center + offsets, center, radius


LEVELS = (50, 90, 95)


def contours(points, center):
    """Empirical Mahalanobis quantiles about the pink forecast endpoint.

    Rank-one samples produce segments. A point mass needs no outline.
    """
    offsets = points - center
    values, axes = np.linalg.eigh(offsets.T @ offsets / len(points))
    if values[-1] <= 0:
        return []
    scales = np.sqrt(np.where(values > values[-1] * 1e-12, values, 0))
    unit = (offsets @ axes) / np.where(scales > 0, scales, 1)
    distances = np.linalg.norm(unit[:, scales > 0], axis=1)
    radii = np.percentile(distances, LEVELS, method="inverted_cdf")
    # Circumscribed polygon so samples on the ellipse stay inside its edges.
    n = 128
    angles = (np.arange(n + 1) * 2 + 1) * np.pi / n
    circle = np.array([np.cos(angles), np.sin(angles)]) / np.cos(np.pi / n)
    shape = (axes * scales) @ circle
    shape[:, -1] = shape[:, 0]
    return [center[:, None] + r * shape for r in radii]


def clip_path(forecast, seconds):
    """Clip the display independently from an available ground estimate."""
    times, path = forecast
    end = times[0] + seconds
    if end >= times[-1]:
        return forecast
    i = int(np.searchsorted(times, end))
    last = np.array([np.interp(end, times, series) for series in path])
    return np.append(times[:i], end), np.column_stack((path[:, :i], last))


def align(path, point):
    """Join a simulated continuation to the latest observation."""
    delta = np.asarray(point) - path[:, 0]
    at_ground = path[2, -1] <= 0.01
    path += delta[:, None]
    if at_ground:
        # Preserve the modeled ground boundary when correcting altitude.
        path[2] -= delta[2] * np.linspace(0, 1, path.shape[1])
    return path
