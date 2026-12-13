"""Loopback-only service. One local console session per process."""

import io, csv, uuid
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
from fastapi import FastAPI, Request, HTTPException
from fastapi.responses import ORJSONResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles
from starlette.middleware.trustedhost import TrustedHostMiddleware
import pandas as pd
import numpy as np
from .advanced import frequency
from .cache import FilterCache
from .bench import generate
from .analysis import windows, tare_mean
from scipy import signal
from .dataset import read
from .filters import REG
from .analysis import build, indices, frame, samples

app = FastAPI(
    default_response_class=ORJSONResponse,
    docs_url=None,
    redoc_url=None,
    openapi_url=None,
)
app.add_middleware(
    TrustedHostMiddleware, allowed_hosts=["127.0.0.1", "localhost", "testserver"]
)
pool = ThreadPoolExecutor(max_workers=1)
state = {"dataset": None, "result": None, "job": None, "cache": FilterCache()}


@app.middleware("http")
async def local(request: Request, call_next):
    origin = request.headers.get("origin")
    if origin and origin != "http://" + request.headers["host"]:
        return ORJSONResponse({"detail": "Only same-origin requests allowed"}, 403)
    resp = await call_next(request)
    resp.headers["Cache-Control"] = "no-store"
    return resp


@app.get("/api/filters")
def filters():
    return [v[0] for v in REG.values()]


def job(fn):
    ident = uuid.uuid4().hex
    task = dict(id=ident, progress=0, label="Queued", done=False)
    state["job"] = task

    def update(n, label):
        if task is not state["job"] or task.get("cancelled"):
            raise InterruptedError("Cancelled")
        task.update(progress=n, label=label)

    def work():
        try:
            update(0.01, "Reading")
            changes = fn(update)
            update(1, "Ready")
            if "dataset" in changes:
                changes["cache"] = FilterCache()
            state.update(changes)
        except Exception as e:
            task.update(error=str(e) or type(e).__name__)
        finally:
            task["done"] = True

    pool.submit(work)
    return ident


@app.get("/api/job")
def status():
    return state["job"]


@app.post("/api/cancel")
def cancel():
    if state["job"]:
        state["job"]["cancelled"] = True
    return True


@app.post("/api/open")
async def upload(request: Request, name: str, policy: str = "keep", column: str = ""):
    body = await request.body()
    return job(
        lambda update: dict(
            dataset=read(body, name, policy, column or None), result=None
        )
    )


def current(result=False):
    ds, r = state["dataset"], state["result"]
    if ds is None or (result and r is None):
        raise HTTPException(409, "Open data and apply filters first")
    return (ds, r) if result else ds


@app.post("/api/bench")
def bench(params: dict):
    def make(update):
        ds = generate(**params)
        return dict(dataset=ds, result=None)

    return job(make)


@app.get("/api/meta")
def meta():
    ds = current()
    return dict(**ds.info, channels=list(ds.meta.values()), generator=ds.generator)


@app.post("/api/run")
def run(cfg: dict):
    ds = current()
    cache = state["cache"]
    return job(lambda update: dict(result=build(ds, cfg, update, cache)))


@app.post("/api/tare")
def preview(body: dict):
    ds = current()
    try:
        return {k: tare_mean(ds, k, body["interval"]) for k in body["ids"]}
    except (ValueError, KeyError, TypeError) as exc:
        raise HTTPException(422, str(exc)) from exc


@app.get("/api/report")
def report():
    ds, r = current(True)
    diag = []
    for k, o in r["series"].items():
        for f, m in o["metrics"].items():
            ex = m["extra"]
            diag.append(
                dict(
                    channel=k,
                    filter=f,
                    cached=m["cached"],
                    ms=m["ms"],
                    params=m["params"],
                    causal=m["causal"],
                    rejected=int(np.sum(ex.get("rejected", 0))),
                    reacquired=int(np.sum(ex.get("reacquired", 0))),
                )
            )
    return dict(
        tares={k: o["tare"] for k, o in r["series"].items() if o["tare"]},
        diag=diag,
        warnings=r["warnings"],
        elapsed=r["elapsed"],
    )


def trace(k, f, u, x, y, **rest):
    return dict(
        k=k,
        f=f,
        u=u,
        x=np.asarray(x, dtype=float).tolist(),
        y=np.asarray(y, dtype=float).tolist(),
        **rest,
    )


@app.get("/api/chart")
def chart(
    view: str = "Signal",
    measure: str = "variance",
    lo: float = -1,
    hi: float = -1,
    pixels: int = 1200,
    detail: str = "signal",
    resample: bool = False,
    envelope: bool = False,
):
    ds, r = current(True)
    t = ds.t
    traces = []
    n = max(
        120,
        min(
            5000,
            2 * pixels,
            150000 // max(1, sum(len(o["data"]) for o in r["series"].values())),
        ),
    )

    def add(k, f, u, x, y, **extra):
        a = max(0, np.searchsorted(x, lo) - 1) if lo >= 0 else 0
        b = min(len(x), np.searchsorted(x, hi, "right") + 1) if hi >= 0 else len(x)
        ix = indices(y, a, b, n)
        stamps = ds.stamps[ix].tolist() if x is t else None
        traces.append(
            trace(k, f, u, x[ix], y[ix], tared=bool(o["tare"]), stamp=stamps, **extra)
        )

    for k, o in r["series"].items():
        unit = o["unit"]
        if view == "Signal" and k in ds.truth and detail == "signal":
            add(k, "truth", unit, t, ds.truth[k] - o["offset"])
        if view == "Anomalies":
            add(k, "raw", unit, t, o["data"]["raw"])
            ev = r["events"]
            ev = ev[ev.element == k].drop_duplicates("elapsed_s")
            if len(ev):
                add(
                    k,
                    "flag",
                    unit,
                    ev.elapsed_s.to_numpy(),
                    ev.observed.fillna(ev.expected).to_numpy(),
                )
            continue
        if (
            view == "Signal"
            and detail == "signal"
            and envelope
            and ds.meta[k].get("pair")
        ):
            for i, c in enumerate(ds.meta[k]["pair"]):
                add(
                    k,
                    "bounds",
                    unit,
                    t,
                    (ds.x[c] - o["offset"]) * o["scale"],
                    fill=bool(i),
                )
        for f, v in o["data"].items():
            if view == "Frequency":
                try:
                    ans = frequency(ds, f, v, detail, o["metrics"].get(f, {}), resample)
                except ValueError as exc:
                    raise HTTPException(422, str(exc))
                if ans is None:
                    continue
                x, y, z = ans
                if z is None:
                    idx = int(np.argmax(y[1:]) + 1) if detail != "Response" else 0
                    u = (
                        "dB"
                        if detail == "Response"
                        else unit + "²/Hz"
                        if detail == "Welch"
                        else unit
                    )
                    add(k, f, u, x, y, peak=x[idx] if idx else None)
                else:
                    step = max(1, len(x) // 300)
                    traces.append(
                        trace(k, f, "Hz", x[::step], y, z=z[:, ::step].tolist())
                    )
            elif view == "Residuals":
                if f == "raw":
                    continue
                e = o["data"]["raw"] - v
                use = e[np.isfinite(e)]
                if not len(use):
                    continue
                if detail == "Histogram":
                    counts, edges = np.histogram(use, bins=60)
                    traces.append(
                        trace(
                            k,
                            f,
                            "count",
                            0.5 * (edges[1:] + edges[:-1]),
                            counts,
                            axis=unit,
                        )
                    )
                elif detail == "Autocorrelation":
                    centered = np.nan_to_num(e - np.mean(use))
                    ac = signal.correlate(centered, centered, method="fft")[
                        len(e) - 1 : len(e) + 199
                    ]
                    traces.append(
                        trace(
                            k,
                            f,
                            "correlation",
                            np.arange(len(ac)),
                            ac / ac[0] if ac[0] else ac * np.nan,
                        )
                    )
                elif detail == "Window variance":
                    cfg = r["config"]
                    st = windows(
                        t,
                        e,
                        60 * cfg["window"],
                        60 * cfg["stride"] if cfg.get("rolling") else None,
                    )
                    add(k, f, unit + "²", st.start_s.to_numpy(), st.variance.to_numpy())
                else:
                    if detail == "Signal + residual":
                        add(k, f, unit, t, v)
                        unit_label = unit + " residual"
                    else:
                        unit_label = unit
                    add(k, f, unit_label, t, e)
            elif view == "Variance":
                st = o["stats"][f]
                u = (
                    "%"
                    if measure in ("reduction_pct", "missing_pct")
                    else unit + "²"
                    if measure == "variance" and unit
                    else unit
                )
                add(k, f, u, st.start_s.to_numpy(), st[measure].to_numpy())
            elif view == "Signal":
                ex = o["metrics"].get(f, {}).get("extra", {})
                if detail == "signal":
                    if envelope and "lower" in ex:
                        for name in ["lower", "upper"]:
                            add(k, "bounds", unit, t, ex[name], fill=name == "upper")
                    add(k, f, unit, t, v)
                elif detail in ex:
                    u = (
                        unit + "/min"
                        if detail == "rate_per_min"
                        else unit
                        if detail in ("innovation", "uncertainty")
                        else "1"
                    )
                    add(k, f, u, t, ex[detail])
    return traces


@app.get("/api/rows")
def rows(
    kind: str = "signals",
    offset: int = 0,
    limit: int = 100,
    sort: str = "",
    descending: bool = False,
):
    ds, r = current(True)
    offset = max(0, offset)
    stop = offset + min(500, max(1, limit))
    if kind == "signals":
        total = len(ds.t)
        df = samples(ds, r, offset, stop)
    else:
        all_rows = (
            r[kind]
            if kind in ("performance", "events")
            else pd.concat(frame(ds, r), ignore_index=True)
        )
        if sort in all_rows.columns:
            all_rows = all_rows.sort_values(sort, ascending=not descending)
        total = len(all_rows)
        df = all_rows.iloc[offset:stop]
    return dict(
        total=total, columns=list(df.columns), rows=df.to_numpy(dtype=object).tolist()
    )


@app.get("/api/export/{kind}")
def export(kind: str):
    ds, r = current(True)

    def stream():
        if kind in ("performance", "events", "residuals"):
            df = r["performance" if kind == "residuals" else kind]
            if kind == "residuals":
                df = df[
                    [
                        "element",
                        "filter",
                        "unit",
                        "residual_mean",
                        "residual_std",
                        "residual_rms",
                    ]
                ]
            yield df.to_csv(index=False)
            return
        if kind == "original":
            reader = csv.reader(
                io.TextIOWrapper(io.BytesIO(ds.original), encoding="utf-8-sig"),
                delimiter=ds.delimiter,
            )
            header = next(reader)
            cols = {ds.time_name}
            for k in r["series"]:
                cols.update(ds.meta[k]["source"] or [k])
            keep = [i for i, name in enumerate(header) if name in cols]
            buf = io.StringIO()
            writer = csv.writer(buf)
            for row in [header]:
                writer.writerow([row[i] for i in keep])
            for row in reader:
                writer.writerow([row[i] if i < len(row) else "" for i in keep])
                if buf.tell() > 65536:
                    yield buf.getvalue()
                    buf.seek(0)
                    buf.truncate()
            yield buf.getvalue()
            return
        frames = (
            frame(ds, r)
            if kind == "variance"
            else (samples(ds, r, i, i + 5000) for i in range(0, len(ds.t), 5000))
        )
        for i, df in enumerate(frames):
            yield df.to_csv(index=False, header=i == 0)

    return StreamingResponse(
        stream(),
        media_type="text/csv",
        headers={"Content-Disposition": f'attachment; filename="signal-{kind}.csv"'},
    )


dist = Path(__file__).resolve().parents[1] / "frontend" / "dist"
if dist.is_dir():
    app.mount("/", StaticFiles(directory=dist, html=True))
