"""CSV parsing, time normalization and channel inventory."""

from dataclasses import dataclass, field
import csv, io, re, hashlib
from decimal import Decimal
import numpy as np
import pandas as pd


@dataclass
class Dataset:
    name: str
    time_name: str
    stamps: np.ndarray
    t: np.ndarray
    x: dict
    meta: dict
    info: dict
    original: bytes
    order: np.ndarray
    delimiter: str
    truth: dict = field(default_factory=dict)
    generator: dict = field(default_factory=dict)


def timebase(raw, header):
    s = raw.str.strip()
    key = header.lower().replace("μ", "u").replace("µ", "u")
    match = re.search(r"(?:^|[^a-z])(ns|us|ms|s|min|h)(?:$|[^a-z])", key)
    if re.fullmatch(r"[+-]?(?:\d+\.?\d*|\.\d+)(?:e[+-]?\d+)?", s.iloc[0], re.I):
        unit = match[1] if match else "s"
        scale = {
            "ns": 1,
            "us": 1000,
            "ms": 10**6,
            "s": 10**9,
            "min": 60 * 10**9,
            "h": 3600 * 10**9,
        }[unit]
        if unit == "ns" and s.str.fullmatch(r"[+-]?\d+").all():
            ns = s.astype("int64").to_numpy(copy=True)
        else:
            ns = np.fromiter(
                (int((Decimal(v) * scale).to_integral_value()) for v in s),
                dtype=np.int64,
            )
        desc = unit if match else "s (assumed)"
    else:
        dates = pd.to_datetime(s, format="ISO8601", utc=True, errors="raise")
        if dates.isna().any():
            raise ValueError("Missing timestamps")
        ns = dates.astype("datetime64[ns, UTC]").astype("int64").to_numpy(copy=True)
        desc = "ISO 8601 UTC"
    if int(ns.max()) - int(ns.min()) > 2**63 - 1:
        raise ValueError("Timestamp range exceeds int64 ns")
    return ns, desc


def read(data, name="recording.csv", policy="keep", time_column=None):
    line = io.BytesIO(data).readline().decode("utf-8-sig")
    sep = max(
        [",", ";", "\t", "|"], key=lambda c: len(next(csv.reader([line], delimiter=c)))
    )
    cols = next(csv.reader([line], delimiter=sep))
    if len(set(cols)) != len(cols) or any(not c.strip() for c in cols):
        raise ValueError("Column names must be unique and nonempty")
    tc = time_column or next(
        (
            c
            for c in cols
            if re.search(
                r"^(?:#\s*)?(?:(?:elapsed|relative|unix|recorded|sample)[ _-]*)?(?:time(?:[ _-]?stamp)?|date(?:[ _-]?time)?|ts|epoch|t)(?:\b|_)",
                c.strip(),
                re.I,
            )
        ),
        None,
    )
    if tc not in cols:
        raise ValueError(
            "Choose the timestamp column by exact name in Settings and reopen."
        )
    df = pd.read_csv(
        io.BytesIO(data),
        sep=sep,
        dtype=str,
        keep_default_na=False,
        encoding="utf-8-sig",
        index_col=False,
    )
    if len(df) < 2:
        raise ValueError("Need at least two data rows.")
    stamps = df.pop(tc)
    ns, desc = timebase(stamps, tc)
    order = np.argsort(ns, kind="stable")
    rev = int((ns[1:] < ns[:-1]).sum())
    sorted_ns = ns[order]
    dup = np.diff(sorted_ns) == 0
    if policy not in ("keep", "first", "last", "error"):
        raise ValueError("Unknown duplicate policy")
    if policy == "error" and dup.any():
        raise ValueError("Duplicate timestamps. Choose another policy in Settings.")
    if policy == "first":
        order = order[np.r_[True, ~dup]]
    if policy == "last":
        order = order[np.r_[~dup, True]]
    elapsed = ns[order] - sorted_ns[0]
    t = elapsed / 1e9
    diff = np.diff(elapsed) / 1e9
    positive = diff[diff > 0]
    if not len(positive):
        raise ValueError("No positive time intervals.")
    dt = float(np.median(positive))
    gaps = diff > 1.5 * dt
    x = {}
    meta = {}
    pairs = {}
    invalid = missing = 0

    def add(k, y, stem, kind, unit, source=None):
        good = np.isfinite(y)
        meta[k] = dict(
            id=k,
            stem=stem,
            kind=kind,
            unit=unit,
            source=source,
            valid=int(good.sum()),
            constant=bool(good.any() and np.ptp(y[good]) == 0),
        )
        x[k] = y

    for c in df:
        a = df[c].str.strip()
        v = pd.to_numeric(a, errors="coerce").to_numpy(dtype=float, copy=True)[order]
        miss = (
            a.str.lower()
            .isin(["", "na", "n/a", "nan", "null", "none"])
            .to_numpy()[order]
        )
        if not np.isfinite(v).any() and not miss.all():
            continue
        invalid += int((~np.isfinite(v) & ~miss).sum())
        missing += int(miss.sum())
        v[~np.isfinite(v)] = np.nan
        label = c.strip()
        u = re.search(r"\s*[\[(]([^\[\]()]+)[\])]\s*$", label)
        unit = u[1].strip() if u else ""
        if u:
            label = label[: u.start()].strip()
        m = re.search(r"[\s._-]+(min(?:imum)?|max(?:imum)?)$", label, re.I)
        kind = (
            ("Minimum" if m[1].lower().startswith("min") else "Maximum")
            if m
            else "Value"
        )
        stem = label[: m.start()] if m else label
        add(c, v, stem, kind, unit)
        if m:
            pairs.setdefault((stem, unit), {})[kind] = c
    if not x:
        raise ValueError("No numeric channels alongside time.")
    count = len(x)
    for (stem, unit), pair in pairs.items():
        if len(pair) != 2:
            continue
        lo, hi = pair["Minimum"], pair["Maximum"]
        for k in [lo, hi]:
            meta[k]["pair"] = [lo, hi]
        for kind, array in [
            ("Midpoint", x[lo] / 2 + x[hi] / 2),
            ("Span", x[hi] - x[lo]),
        ]:
            k = f"{stem} {kind}" + (f" ({unit})" if unit else "")
            while k in x:
                k += " [derived]"
            add(k, array, stem, kind, unit, [lo, hi])
            meta[k]["pair"] = [lo, hi]
    info = dict(
        name=name,
        sha256=hashlib.sha256(data).hexdigest(),
        timeColumn=tc,
        timeUnit=desc,
        rows=len(t),
        sourceRows=len(df),
        duration=float(t[-1]),
        median=dt,
        rate=1 / dt,
        effectiveRate=(len(t) - 1) / t[-1],
        minInterval=float(diff.min()),
        maxInterval=float(diff.max()),
        gaps=int(gaps.sum()),
        estimatedLost=int(np.sum(np.rint(diff[gaps] / dt) - 1)),
        duplicates=int(dup.sum()),
        policy=policy,
        reversals=rev,
        irregular=bool(np.any(abs(diff - dt) > dt * 0.02)),
        missing=missing,
        invalid=invalid,
        validPercent=100 * (1 - (missing + invalid) / (len(t) * count)),
        numeric=count,
        ignored=len(df.columns) - count,
    )
    return Dataset(
        name, tc, stamps.to_numpy()[order], t, x, meta, info, data, order, sep
    )
