"""Run one synthetic workload per process. No private data or network."""

import json, sys, time, platform
import psutil
import orjson
from backend.dataset import read
from backend.analysis import build
from backend.cache import FilterCache
from backend.app import chart, state

n, w = map(int, sys.argv[1:])
if w == 1:
    data = b"Time (ns),Bench.Input (V)\n" + b"".join(
        f"{1700000000000000000 + i * 10000000},{(i % 97) / 100:.2f}\n".encode()
        for i in range(n)
    )
else:
    header = "Time (s)," + ",".join(f"Bus.S{i}.value (V)" for i in range(w)) + "\n"
    data = (
        header + "".join(str(i) + ("," + str(i % 29)) * w + "\n" for i in range(n))
    ).encode()
start = time.perf_counter()
ds = read(data)
read_s = time.perf_counter() - start
cfg = dict(
    ids=list(ds.x)[: min(8, w)],
    filters=["kalman", "sma", "ema"],
    params={},
    window=30,
    common=True,
)
cache = FilterCache()
times = []
for _ in range(2):
    start = time.perf_counter()
    r = build(ds, cfg, lambda *_: None, cache)
    times.append(time.perf_counter() - start)
state.update(dataset=ds, result=r)
start = time.perf_counter()
b = orjson.dumps(chart(pixels=1100))
render = time.perf_counter() - start
info = psutil.Process().memory_info()
print(
    json.dumps(
        dict(
            n=n,
            w=w,
            selected=len(cfg["ids"]),
            read=read_s,
            analysis=times[0],
            cached=times[1],
            view=render,
            bytes=len(b),
            peak_mib=getattr(info, "peak_wset", info.rss) / 2**20,
            cpu=platform.processor(),
            system=platform.platform(),
            python=platform.python_version(),
        )
    )
)
