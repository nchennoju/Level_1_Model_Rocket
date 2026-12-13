import numpy as np
import pandas as pd
import time, json
from .advanced import metrics as performance, detect, EVENTS
from .filters import apply, REG, estimate


def reduce_pct(raw, filtered):
    return 100 * (1 - filtered / raw) if raw > 0 else np.nan


def windows(t, y, width, step=None):
    step = step or width
    if min(width, step) <= 0 or not np.isfinite([width, step]).all():
        raise ValueError("Window and stride must be positive")
    count = int(np.floor(t[-1] / step)) + 1
    if count > 200000:
        raise ValueError("More than 200,000 windows. Increase the stride.")
    starts = np.arange(count) * step
    bounds = np.searchsorted(t, starts)
    ends = np.searchsorted(t, starts + width)
    rows = []
    for a, b in zip(bounds, ends):
        v = y[a:b]
        v = v[np.isfinite(v)]
        n = len(v)
        if n:
            med = np.median(v)
            row = [
                np.mean(v),
                med,
                (np.var(v, ddof=1) if np.ptp(v) else 0.0) if n > 1 else np.nan,
                np.min(v),
                np.max(v),
                np.median(abs(v - med)),
                np.sqrt(np.mean(v * v)),
            ]
        else:
            row = [np.nan] * 7
        rows.append([b - a, n, *row])
    frame = pd.DataFrame(
        rows,
        columns=[
            "samples",
            "valid",
            "mean",
            "median",
            "variance",
            "minimum",
            "maximum",
            "mad",
            "rms",
        ],
    )
    frame.insert(0, "start_s", starts)
    frame.insert(1, "end_s", starts + width)
    frame["std"] = np.sqrt(frame.variance)
    frame["peak_to_peak"] = frame.maximum - frame.minimum
    frame["missing_pct"] = 100 * (1 - frame.valid / frame.samples)
    return frame


def indices(y, a, b, n):
    if b - a <= n:
        return np.arange(a, b)
    size = max(1, int(np.ceil((b - a) / max(1, n // 3))))
    tail = (-(b - a)) % size
    z = np.pad(y[a:b], (0, tail), constant_values=np.nan).reshape(-1, size)
    ok = np.isfinite(z)
    lo = np.where(ok, z, np.inf).argmin(1)
    hi = np.where(ok, z, -np.inf).argmax(1)
    starts = np.arange(0, b - a, size) + a
    missing = starts + (~ok).argmax(1)
    return np.unique(
        np.r_[a, starts + lo, starts + hi, missing[(~ok.all(1)) & (missing < b)], b - 1]
    )


def tare_mean(ds, k, interval):
    start, end = map(float, interval)
    if not 0 <= start <= end <= ds.t[-1]:
        raise ValueError("Choose a tare window within the recording")
    first = np.searchsorted(ds.t, start)
    last = np.searchsorted(ds.t, end, side="right")
    samples = ds.x[k][first:last]
    valid = samples[np.isfinite(samples)]
    if not valid.size:
        raise ValueError(f"No valid samples in tare window for {k}")
    return dict(
        start=start,
        end=end,
        count=len(valid),
        offset=float(np.mean(valid)),
        unit=ds.meta[k]["unit"],
    )


def build(ds, cfg, progress, cache=None):
    ids = list(dict.fromkeys(cfg["ids"]))
    if not ids:
        raise ValueError("Select at least one element")
    output = {}
    events = []
    perf = []
    warnings = []
    elapsed = {}
    for i, k in enumerate(ids):
        progress(i / len(ids), "Processing " + k)
        scale = 0.001**-1 if cfg.get("mv") and ds.meta[k]["unit"] == "V" else 1
        interval = cfg.get("tares", {}).get(k)
        tare = tare_mean(ds, k, interval) if interval is not None else None
        offset = tare["offset"] if tare else 0.0
        baseline = ds.x[k] - offset if tare else ds.x[k]
        y = baseline * scale
        unit = "mV" if scale != 1 else ds.meta[k]["unit"]
        data = dict(raw=y)
        metrics = {}
        source = baseline
        valid = True
        causal = True
        stages = []
        for f in cfg["filters"]:
            if f not in REG:
                raise ValueError("Unknown algorithm")
            if not valid:
                break
            args = dict(cfg["params"].get(f, {}))
            if f in ("kalman", "rts") and cfg.get("preset", "Custom") != "Custom":
                factor = {
                    "Responsive": 1.0,
                    "Light": 0.1,
                    "Moderate": 0.01,
                    "Heavy": 0.0001,
                    "Extreme": 1e-6,
                }[cfg["preset"]]
                args.update(
                    auto=True,
                    q=estimate(source) ** 2 * factor / (ds.info["median"] / 60) ** 3,
                )
            progress(
                (i + 0.55 * (len(metrics) + 1) / len(cfg["filters"])) / len(ids),
                f"{k} / {f}",
            )
            stages.append((f, json.dumps(args, sort_keys=True)))
            key = (
                ds.info["sha256"],
                ds.info["timeColumn"],
                ds.info["policy"],
                k,
                scale,
                offset,
                tuple(stages if cfg.get("pipeline") else stages[-1:]),
            )
            tick = time.perf_counter()
            try:

                def calculate():
                    return apply(f, ds.t, source, args, ds.info["median"])

                if cache is None:
                    (z, extra, p), hit = calculate(), False
                else:
                    (z, extra, p), hit = cache.compute(key, calculate)
            except (ValueError, ArithmeticError) as exc:
                warnings.append(f"{k} / {f}: {exc}")
                if cfg.get("pipeline"):
                    valid = False
                continue
            duration = (time.perf_counter() - tick) * 1000
            elapsed[f] = elapsed.get(f, 0) + duration
            if scale != 1:
                dimensional = {
                    "rate_per_min",
                    "uncertainty",
                    "innovation",
                    "lower",
                    "upper",
                }
                extra = {
                    name: v * scale if name in dimensional else v
                    for name, v in extra.items()
                }
            data[f] = z * scale if scale != 1 else z
            causal = (
                (causal or not cfg.get("pipeline"))
                and not tare
                and REG[f][0]["causal"]
                and not p.get("auto", False)
                and not p.get("offline", False)
            )
            metrics[f] = dict(
                cached=hit, ms=duration, extra=extra, params=p, causal=causal
            )
            if cfg.get("pipeline"):
                source = z
        if cfg.get("pipeline") and not valid:
            warnings.append("Pipeline stopped at failed stage")
        width = float(cfg["window"]) * 60
        stride = float(cfg["stride"]) * 60 if cfg.get("rolling") else None
        common = (
            np.logical_and.reduce([np.isfinite(v) for v in data.values()])
            if cfg.get("common")
            else None
        )
        stats = {}
        for f, v in data.items():
            progress((i + 0.6) / len(ids), "Statistics " + k)
            st = windows(
                ds.t,
                v if common is None else np.where(common, v, np.nan),
                width,
                stride,
            )
            stats[f] = st
            base = stats["raw"].variance
            st["reduction_pct"] = 100 * (1 - st.variance / base.where(base > 0))
        output[k] = dict(
            tare=tare,
            offset=offset,
            unit=unit,
            scale=scale,
            data=data,
            metrics=metrics,
            stats=stats,
        )
        perf.extend(performance(ds, k, output[k]))
        if cfg.get("detect", True):
            events.extend(detect(ds, k, output[k], cfg))
    progress(0.98, "Finishing tables")
    return dict(
        events=pd.DataFrame(events, columns=EVENTS).sort_values("elapsed_s"),
        performance=pd.DataFrame(perf),
        series=output,
        warnings=warnings,
        elapsed=elapsed,
        config=cfg,
    )


def frame(ds, result):
    for k, obj in result["series"].items():
        for f, st in obj["stats"].items():
            yield st.assign(
                element=k,
                algorithm=f,
                unit=obj["unit"],
                variance_unit=obj["unit"] + "²",
            )


def samples(ds, result, start, end):
    out = {ds.time_name: ds.stamps[start:end], "elapsed_s": ds.t[start:end]}
    for k, obj in result["series"].items():
        if k in ds.truth:
            out[k + " | truth"] = ds.truth[k][start:end] - obj["offset"]
        for f, values in obj["data"].items():
            prefix = (
                k if f == "raw" and obj["scale"] == 1 else f"{k} | {f} [{obj['unit']}]"
            )
            if obj["tare"]:
                prefix += " | tared"
            out[prefix] = values[start:end]
            if f != "raw":
                out[prefix + " | residual"] = (
                    obj["data"]["raw"][start:end] - values[start:end]
                )
                for key, v in obj["metrics"][f]["extra"].items():
                    out[prefix + " | " + key] = v[start:end]
    return pd.DataFrame(out)
