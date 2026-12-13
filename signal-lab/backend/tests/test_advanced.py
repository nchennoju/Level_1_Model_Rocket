import numpy as np
import pytest
from backend.bench import generate
from backend.filters import apply
from backend.advanced import frequency
from backend.analysis import build


def test_ground_truth():
    ds = generate(shape="Constant", seed=15)
    k = next(iter(ds.x))
    r = build(
        ds,
        dict(ids=[k], window=1, params={}, filters=["kalman", "rts", "ema"]),
        lambda *_: None,
    )
    metrics = r["performance"].set_index("filter")
    assert metrics.loc["rts", "rmse"] < metrics.loc["raw", "rmse"]
    assert not metrics.loc["rts", "causal"]
    assert np.isfinite(metrics.loc["ema", "bias"])


def test_fft():
    ds = generate(freq=2, noise=0)
    v = next(iter(ds.x.values()))
    x, y, _ = frequency(ds, "raw", v, "FFT", {}, False)
    assert x[y.argmax()] == pytest.approx(2)
    assert y.max() == pytest.approx(1)
    ds = generate(irregular=True)
    v = next(iter(ds.x.values()))
    with pytest.raises(ValueError):
        frequency(ds, "raw", v, "Welch", {}, False)
    assert len(frequency(ds, "raw", v, "Welch", {}, True)[0]) > 1


def test_faults_and_pipeline():
    ds = generate(spikes=True, frozen=True, missing=True)
    k = next(iter(ds.x))
    orig = ds.x[k].copy()
    r = build(
        ds,
        dict(ids=[k], filters=["median", "ema"], window=1, params={}, pipeline=True),
        lambda *_: None,
    )
    assert {"Missing", "Frozen", "Hampel"} <= set(r["events"].method)
    a = apply("median", ds.t, orig, {}, 0.02)[0]
    b = apply("ema", ds.t, a, {}, 0.02)[0]
    np.testing.assert_allclose(b, r["series"][k]["data"]["ema"])
    np.testing.assert_allclose(ds.x[k], orig)


def test_rolling():
    from backend.analysis import windows

    r = windows(np.arange(5), np.arange(5.0), 3, 1)
    np.testing.assert_equal(r.valid.to_numpy(), [3, 3, 3, 2, 1])
