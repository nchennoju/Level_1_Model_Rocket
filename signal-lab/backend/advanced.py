import numpy as np
import pandas as pd
from scipy import signal
from .filters import apply, hampel, design


def rms(x):
    return float(np.sqrt(np.mean(x * x))) if len(x) else None


def lag(y, x, dt):
    if len(x) < 4 or not np.ptp(x) or not np.ptp(y):
        return None
    corr = signal.correlate(y - y.mean(), x - x.mean(), method="fft")
    return (int(corr.argmax()) - len(x) + 1) * dt


def metrics(ds, k, o):
    data = o["data"]
    raw = data["raw"]
    truth = ds.truth.get(k)
    if truth is not None:
        truth = truth - o["offset"]
    for f, v in data.items():
        m = o["metrics"].get(f, {})
        ok = np.isfinite(v) & np.isfinite(raw)
        x, y = raw[ok], v[ok]
        r = x - y
        base = (np.var(x, ddof=1) if np.ptp(x) else 0.0) if len(x) > 1 else None
        var = (np.var(y, ddof=1) if np.ptp(y) else 0.0) if len(y) > 1 else None
        u = o["unit"]
        item = dict(
            element=k,
            filter=f,
            unit=u,
            raw_var=base,
            variance=var,
            reduction_pct=100 * (1 - var / base) if base else None,
            residual_mean=np.mean(r) if len(r) else None,
            residual_std=np.std(r, ddof=1) if len(r) > 1 else None,
            residual_rms=rms(r),
            peak_loss=np.max(abs(x)) - np.max(abs(y)) if len(x) else None,
            lag_est_s=lag(y, truth[ok] if truth is not None else x, ds.info["median"])
            if len(y) == len(v) and not ds.info["irregular"]
            else None,
            ms=m.get("ms", 0.0),
            coverage_pct=100 * len(y) / len(v),
            rejected=int(np.sum(m.get("extra", {}).get("rejected", 0))),
            causal=m.get("causal", True),
        )
        if truth is not None and len(y):
            err = y - truth[ok]
            pk = np.max(abs(truth))
            item.update(
                rmse=rms(err),
                mae=np.mean(abs(err)),
                bias=np.mean(err),
                peak_preserved_pct=100 * np.max(abs(y)) / pk if pk else None,
                step90_s=None,
            )
            if ds.generator.get("shape") == "Step" and pk:
                i = np.argmax(abs(ds.truth[k]) > 0)
                found = np.flatnonzero(
                    (v[i:] - truth[0]) / (truth[-1] - truth[0]) >= 0.9
                )
                if len(found):
                    item["step90_s"] = ds.t[i + found[0]] - ds.t[i]
        yield item


EVENTS = [
    "timestamp",
    "elapsed_s",
    "element",
    "method",
    "observed",
    "expected",
    "deviation",
    "severity",
    "duration_s",
    "status",
]


def detect(ds, k, o, cfg):
    t = ds.t
    y = o["data"]["raw"]
    w = max(3, int(cfg.get("detectWindow", 15)))
    z = float(cfg.get("threshold", 4))
    s = pd.Series(y)
    prev = s.shift(1).rolling(w, min_periods=3)
    avg = prev.mean().to_numpy()
    std = prev.std().to_numpy()
    delta = np.diff(y, prepend=np.nan)
    dt = np.diff(t, prepend=np.nan)
    rate = np.divide(delta, dt, out=np.full_like(y, np.nan), where=dt > 0)

    def limit(x):
        a = x[np.isfinite(x)]
        if not len(a):
            return np.inf
        return max(1e-12, z * 1.4826 * np.median(abs(a - np.median(a))))

    kf = o["metrics"].get("kalman", {}).get("extra")
    if not kf or cfg.get("pipeline"):
        kf = apply(
            "kalman",
            t,
            ds.x[k] - o["offset"],
            cfg["params"].get("kalman", {}),
            ds.info["median"],
        )[1]
        kf["innovation"] *= o["scale"]
    masks = [
        ("Missing", ~np.isfinite(y), avg),
        ("Innovation", abs(kf["normalized"]) > z, y - kf["innovation"]),
        ("Hampel", hampel(y, w, z)[1], prev.median().to_numpy()),
        ("Rolling Z", abs(y - avg) > z * std, avg),
        ("Step", abs(delta) > limit(delta), y - delta),
        ("Rate", abs(rate) > (cfg.get("rateLimit") or limit(rate)), y - delta),
        ("Frozen", (s.rolling(w).max() - s.rolling(w).min()).to_numpy() == 0, avg),
        (
            "High variance",
            std > z * np.nanmedian(std)
            if np.isfinite(std).any()
            else np.zeros(len(t), bool),
            avg,
        ),
    ]
    pair = ds.meta[k].get("pair")
    if pair:
        masks.append(
            ("Invalid bounds", ds.x[pair[0]] > ds.x[pair[1]], np.full_like(y, np.nan))
        )
    for method, mask, expected in masks:
        if method in cfg.get("disabledDetectors", []):
            continue
        for a, b in np.flatnonzero(np.diff(np.r_[False, mask, False])).reshape(-1, 2):
            rejected = bool(kf["rejected"][a])
            status = (
                "Missing"
                if not np.isfinite(y[a])
                else "Rejected"
                if rejected
                else "Reacquired"
                if kf["reacquired"][a]
                else "Accepted"
            )
            yield [
                ds.stamps[a],
                t[a],
                k,
                method,
                y[a],
                expected[a],
                y[a] - expected[a],
                "High"
                if rejected or method in ("Missing", "Invalid bounds")
                else "Review",
                t[b - 1] - t[a],
                status,
            ]


def frequency(ds, f, v, mode, m, resample):
    dt = ds.info["median"]
    fs = 1 / dt
    if mode == "Response":
        if f not in ("low", "high", "band", "notch", "sma", "ema", "savgol"):
            return
        p = m["params"]
        if f in ("low", "high", "band", "notch"):
            x, h = signal.sosfreqz(design(f, p, dt), fs=fs)
            if f == "low" or p.get("offline"):
                h = abs(h) ** 2
        elif f == "ema":
            x, h = signal.freqz([p["alpha"]], [1, p["alpha"] - 1], fs=fs)
        else:
            b = (
                signal.savgol_coeffs(p["window"], p["degree"])
                if f == "savgol"
                else np.ones(p["window"]) / p["window"]
            )
            x, h = signal.freqz(b, fs=fs)
        return x, 20 * np.log10(np.maximum(abs(h), 1e-10)), None
    if ds.info["irregular"] or not np.isfinite(v).all():
        if not resample:
            raise ValueError(
                "Irregular or missing data. Enable linear resampling for spectral analysis."
            )
        keep = np.isfinite(v)
        t = ds.t[keep]
        if len(t) < 4:
            raise ValueError("Insufficient observations")
        if np.any(np.diff(t) == 0):
            raise ValueError("Resolve duplicate times before spectral analysis")
        if (t[-1] - t[0]) / dt > 5000000:
            raise ValueError("Resampled series exceeds 5M samples")
        v = np.interp(np.arange(t[0], t[-1] + dt * 0.001, dt), t, v[keep])
    if len(v) < 4:
        raise ValueError("Need at least four samples")
    if mode == "Welch":
        x, y = signal.welch(v, fs, nperseg=min(1024, len(v)))
        return x, y, None
    if mode == "Spectrogram":
        x, t, z = signal.spectrogram(v, fs, nperseg=min(256, len(v)))
        return t, x, 10 * np.log10(np.maximum(z, 1e-30))
    x = np.fft.rfftfreq(len(v), dt)
    y = abs(np.fft.rfft(v - v.mean())) * 2 / len(v)
    if len(v) % 2 == 0:
        y[-1] *= 0.5
    return x, y, None
