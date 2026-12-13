from .dataset import read
import pandas as pd
import numpy as np


def generate(
    shape="Sine",
    n=3000,
    hz=50.0,
    seed=42,
    amplitude=1.0,
    freq=1.0,
    noise=0.1,
    spikes=False,
    drift=False,
    frozen=False,
    intermittent=False,
    missing=False,
    irregular=False,
):
    if not 20 <= n <= 2000000 or not 0 < hz <= 1e7 or not 0 <= freq < hz / 2:
        raise ValueError("Check sample count, rate and frequency below Nyquist.")
    rng = np.random.default_rng(seed)
    t = np.arange(n) / hz
    if irregular:
        t[1:] = np.cumsum(rng.uniform(0.7, 1.3, n - 1)) / hz
    u = t / t[-1]
    truth = (
        amplitude
        * {
            "Constant": lambda: np.ones(n),
            "Sine": lambda: np.sin(2 * np.pi * t * freq),
            "Step": lambda: (u >= 0.4).astype(float),
            "Ramp": lambda: u,
            "Polynomial": lambda: 4 * (u - 0.5) ** 2,
        }[shape]()
    )
    y = truth + rng.normal(0, noise, n)
    if spikes:
        y[::113] += amplitude * 3
    if drift:
        y += amplitude * u * 0.4
    if frozen:
        y[n // 3 : n // 2] = y[n // 3]
    if intermittent:
        y[(u > 0.6) & (u < 0.7)] = np.nan
    if missing:
        y[rng.random(n) < 0.025] = np.nan
    data = pd.DataFrame(
        {"Time (ns)": np.rint(t * 1e9).astype("int64"), "Bench.signal (au)": y}
    )
    ds = read(data.to_csv(index=False).encode(), "Synthetic · " + shape)
    ds.truth[next(iter(ds.x))] = truth
    ds.generator = dict(
        shape=shape,
        n=n,
        hz=hz,
        seed=seed,
        amplitude=amplitude,
        freq=freq,
        noise=noise,
        spikes=spikes,
        drift=drift,
        frozen=frozen,
        intermittent=intermittent,
        missing=missing,
        irregular=irregular,
    )
    return ds
