"""Registry and causal estimators. Time inputs are seconds, Kalman state uses minutes."""

import numpy as np
import pandas as pd
from scipy import signal
from numba import njit


def param(name, default, lo=0, hi=1e12, unit="", log=False, desc=""):
    return dict(
        name=name,
        default=default,
        min=lo,
        max=hi,
        unit=unit,
        log=log,
        type="bool"
        if type(default) == bool
        else "integer"
        if type(default) == int
        else "number",
        description=desc or name,
    )


SPAN = param("Window", 7, 1, 100001, "samples")
ALPHA = param("EMA weight", 0.25, 0.00001, 1)
GATE = param("Threshold", 3.0, 0, 100, "σ")
CUT = param("Cutoff", 0.002, 1e-10, 1e9, "Hz", True)
ORDER = param("Order", 3, 1, 12)
KF = dict(
    auto=param(
        "Estimate noise",
        True,
        desc="Calibrate from the complete record. Disable for strict causality.",
    ),
    sigma=param("Measurement σ", 0.01, 1e-15, 1e12, "unit", True),
    R=param("Variance R", 0.0001, 1e-30, 1e24, "unit²", True),
    q=param(
        "Process Q",
        0.00001,
        1e-30,
        1e24,
        "unit²/min³",
        True,
        "Continuous white rate diffusion",
    ),
    p0=param("Initial diagonal P", 1.0, 1e-20, 1e15),
    gate=param("Innovation gate", 4.0, 0, 100, "σ", False, "Zero disables gating"),
    limit=param("Rejection limit", 4, 1, 100000),
    reacquire=param("Reacquire", True),
)
REG = {}


def register(key, name, color, params, causal=True):
    def wrap(fn):
        REG[key] = (
            dict(id=key, name=name, color=color, params=params, causal=causal),
            fn,
        )
        return fn

    return wrap


def defaults(key):
    return {k: v["default"] for k, v in REG[key][0]["params"].items()}


def resolve(key, overrides):
    p = defaults(key)
    for k, v in overrides.items():
        if k not in p:
            continue
        spec = REG[key][0]["params"][k]
        if spec["type"] == "bool":
            if type(v) != bool:
                raise ValueError(k + " must be boolean")
        elif (
            type(v) not in (float, int)
            or not spec["min"] <= v <= spec["max"]
            or spec["type"] == "integer"
            and int(v) != v
        ):
            raise ValueError("Invalid " + spec["name"])
        p[k] = int(v) if spec["type"] == "integer" else v
    if key in ("kalman", "rts"):
        if "R" in overrides and "sigma" not in overrides:
            p["sigma"] = np.sqrt(p["R"])
        p["R"] = p["sigma"] ** 2
    return p


@njit(cache=True, nogil=True)
def forward(t, y, q, R, p0, gate, limit, reacquire):
    # Symmetric two-state covariance stored as P00, P01, P11.
    out = np.full((len(y), 11), np.nan)
    x = np.nan
    v = b = 0.0
    a = c = p0
    rejects = 0
    for i, z in enumerate(y):
        dt = (t[i] - t[i - 1]) / 60 if i else 0.0
        out[i, 9] = out[i, 10] = 0.0
        if np.isnan(x):
            if np.isnan(z):
                continue
            x = z
        else:
            x += v * dt
            a, b, c = (
                a + 2 * dt * b + dt * dt * c + q * dt**3 / 3,
                b + dt * c + q * dt * dt / 2,
                c + q * dt,
            )
            if np.isfinite(z):
                S = a + R
                e = z - x
                n = e / np.sqrt(S)
                k = a / S
                l = b / S
                out[i, 5] = e
                out[i, 6] = n
                out[i, 7] = n * n
                out[i, 8] = k
                if gate and abs(n) > gate:
                    rejects += 1
                    if reacquire and rejects >= limit:
                        x = z
                        v = b = 0.0
                        a = c = p0
                        rejects = 0
                        out[i, 10] = 1.0
                    else:
                        out[i, 9] = 1.0
                else:
                    rejects = 0
                    x += k * e
                    v += l * e
                    # Joseph form (I-KH)P(I-KH)' + KRK'
                    m = 1 - k
                    a, b, c = (
                        m * m * a + k * k * R,
                        m * (b - l * a) + k * l * R,
                        c - 2 * l * b + l * l * (a + R),
                    )
        out[i, 0] = x
        out[i, 1] = v
        out[i, 2] = a
        out[i, 3] = b
        out[i, 4] = c
    return out


def estimate(y):
    d = np.diff(y)
    d = d[np.isfinite(d)]
    return (
        max(float(np.median(abs(d - np.median(d)))) / 0.95387255, 1e-12)
        if len(d)
        else 1e-12
    )


def state(t, y, p, smooth=False):
    if p["auto"]:
        p["sigma"] = estimate(y)
        p["R"] = p["sigma"] ** 2
    a = forward(t, y, p["q"], p["R"], p["p0"], p["gate"], p["limit"], p["reacquire"])
    if smooth:
        backward(t, a, p["q"])
    u = np.sqrt(np.maximum(a[:, 2], 0))
    x = a[:, 0].copy()
    return x, dict(
        rate_per_min=a[:, 1],
        uncertainty=u,
        innovation=a[:, 5],
        normalized=a[:, 6],
        NIS=a[:, 7],
        gain=a[:, 8],
        rejected=a[:, 9],
        reacquired=a[:, 10],
        lower=x - 2 * u,
        upper=x + 2 * u,
    )


@register("kalman", "Kalman", "#60b9ff", KF)
def kalman(t, y, p, dt):
    return state(t, y, p)


@njit(cache=True, nogil=True)
def ema(y, alpha):
    z = np.empty_like(y)
    x = np.nan
    for i, a in enumerate(y):
        if np.isfinite(a):
            x = a if np.isnan(x) else x + alpha * (a - x)
            z[i] = x
        else:
            z[i] = np.nan
    return z


@register("sma", "Moving average", "#ad9cff", dict(window=SPAN))
def sma(t, y, p, dt):
    return pd.Series(y).rolling(p["window"], min_periods=1).mean().to_numpy(
        copy=True
    ), {}


@register("ema", "Exponential average", "#ff9b66", dict(alpha=ALPHA))
def smooth(t, y, p, dt):
    return ema(y, p["alpha"]), {}


@register("median", "Rolling median", "#91dc94", dict(window=SPAN))
def median(t, y, p, dt):
    return pd.Series(y).rolling(p["window"], min_periods=1).median().to_numpy(
        copy=True
    ), {}


@njit(cache=True, nogil=True)
def hampel(y, w, threshold):
    z = y.copy()
    flag = np.zeros(len(y), np.bool_)
    for i in range(2, len(y)):
        if np.isnan(y[i]):
            continue
        vals = y[max(i - w + 1, 0) : i + 1]
        center = np.nanmedian(vals)
        mad = np.nanmedian(np.abs(vals - center))
        if np.abs(y[i] - center) > threshold * 1.4826 * mad:
            z[i] = center
            flag[i] = True
    return z, flag


@register(
    "hampel", "Hampel + EMA", "#dae587", dict(window=SPAN, threshold=GATE, alpha=ALPHA)
)
def robust(t, y, p, dt):
    z, flag = hampel(y, p["window"], p["threshold"])
    return ema(z, p["alpha"]), dict(rejected=flag)


def chunks(y, fn):
    z = np.full_like(y, np.nan)
    edges = np.flatnonzero(np.diff(np.r_[False, np.isfinite(y), False]))
    for a, b in edges.reshape(-1, 2):
        try:
            z[a:b] = fn(y[a:b])
        except ValueError:
            continue
    if not np.isfinite(z).any():
        raise ValueError("Insufficient contiguous data for this window or filter order")
    return z, {}


def butter(p, dt, mode="lowpass"):
    if p["cutoff"] >= 0.5 / dt:
        raise ValueError("Cutoff must be below Nyquist")
    return signal.butter(p["order"], p["cutoff"], btype=mode, fs=1 / dt, output="sos")


@register(
    "low", "Butterworth low-pass", "#ffd174", dict(cutoff=CUT, order=ORDER), False
)
def low(t, y, p, dt):
    sos = butter(p, dt)
    return chunks(y, lambda a: signal.sosfiltfilt(sos, a))


@register(
    "savgol",
    "Savitzky–Golay",
    "#a9d4f0",
    dict(window=SPAN, degree=param("Degree", 2, 0, 10)),
    False,
)
def sg(t, y, p, dt):
    if p["window"] % 2 == 0 or p["degree"] >= p["window"]:
        raise ValueError("Use an odd window larger than degree")
    return chunks(y, lambda a: signal.savgol_filter(a, p["window"], p["degree"]))


def apply(key, t, y, config, dt):
    p = resolve(key, config)
    z, extra = REG[key][1](t, y, p, dt)
    z[~np.isfinite(y)] = np.nan
    return z, extra, p


@njit(cache=True, nogil=True)
def backward(t, a, q):
    # RTS recursion. Do not carry information through a reacquisition reset.
    for i in range(len(t) - 2, -1, -1):
        if np.isnan(a[i, 0]) or a[i + 1, 10]:
            continue
        dt = (t[i + 1] - t[i]) / 60.0
        p, b, c = a[i, 2], a[i, 3], a[i, 4]
        u = p + 2 * b * dt + c * dt**2 + q * dt**3 / 3
        w = b + dt * c + q * dt**2 / 2
        v = c + q * dt
        det = u * v - w * w
        if det <= 0:
            continue
        g = ((p + dt * b) * v - b * w) / det
        h = (b * u - (p + dt * b) * w) / det
        k = ((b + dt * c) * v - c * w) / det
        l = (c * u - (b + dt * c) * w) / det
        dx = a[i + 1, 0] - a[i, 0] - a[i, 1] * dt
        dv = a[i + 1, 1] - a[i, 1]
        a[i, 0] += g * dx + h * dv
        a[i, 1] += k * dx + l * dv
        du, dw, dv = a[i + 1, 2] - u, a[i + 1, 3] - w, a[i + 1, 4] - v
        a[i, 2] += g * g * du + 2 * g * h * dw + h * h * dv
        a[i, 3] += g * k * du + (g * l + h * k) * dw + h * l * dv
        a[i, 4] += k * k * du + 2 * k * l * dw + l * l * dv


@register("rts", "RTS smoother", "#bc8df0", KF, False)
def rts(t, y, p, dt):
    return state(t, y, p, True)


@register(
    "gaussian",
    "Gaussian",
    "#f6bc91",
    dict(width=param("Gaussian σ", 2.0, 0.05, 1000, "samples")),
    False,
)
def gaussian(t, y, p, dt):
    from scipy.ndimage import gaussian_filter1d

    return chunks(y, lambda a: gaussian_filter1d(a, p["width"]))


@njit(cache=True, nogil=True)
def euro(t, y, mincut, beta, dc):
    last = -1
    delta = 0.0
    z = y.copy()
    x = 0.0
    for i, v in enumerate(y):
        if np.isnan(v):
            continue
        if last < 0:
            x = v
        else:
            d = t[i] - t[last]
            if d > 0:
                delta += ((v - y[last]) / d - delta) / (1 + 1 / (2 * np.pi * d * dc))
                x += (v - x) / (1 + 1 / (2 * np.pi * d * (mincut + beta * abs(delta))))
        z[i] = x
        last = i
    return z


@register(
    "euro",
    "One Euro",
    "#e2ed85",
    dict(
        cutoff=CUT,
        beta=param("Speed coefficient", 0.1, 0, 1e6),
        derivative=param("Derivative cutoff", 1.0, 1e-9, 1e6, "Hz", True),
    ),
)
def one_euro(t, y, p, dt):
    return euro(t, y, p["cutoff"], p["beta"], p["derivative"]), {}


def design(key, p, dt):
    if key == "low":
        return butter(p, dt)
    if p["cutoff"] >= 0.5 / dt:
        raise ValueError("Cutoff must be below Nyquist")
    if key == "notch":
        return signal.tf2sos(*signal.iirnotch(p["cutoff"], p["quality"], fs=1 / dt))
    if key == "high":
        return butter(p, dt, "highpass")
    if not p["cutoff"] < p["upper"] < 0.5 / dt:
        raise ValueError("Require cutoff < upper < Nyquist")
    return signal.butter(
        p["order"], [p["cutoff"], p["upper"]], fs=1 / dt, btype="bandpass", output="sos"
    )


def configurable(key, name, color, params):
    @register(
        key,
        name,
        color,
        dict(cutoff=CUT, **params, offline=param("Zero phase · offline", False)),
    )
    def run(t, y, p, dt):
        sos = design(key, p, dt)
        fn = signal.sosfiltfilt if p["offline"] else signal.sosfilt
        return chunks(y, lambda a: fn(sos, a))


configurable("high", "High-pass", "#c3a1fb", dict(order=ORDER))
configurable(
    "band",
    "Band-pass",
    "#75d6f8",
    dict(order=ORDER, upper=param("Upper", 0.006, 1e-9, 1e9, "Hz", True)),
)
configurable(
    "notch", "Notch", "#eab787", dict(quality=param("Quality factor", 30.0, 0.01, 1e6))
)
