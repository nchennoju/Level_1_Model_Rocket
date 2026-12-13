import os
from pathlib import Path
import numpy as np
import pandas as pd
import pytest
from backend.dataset import read
from backend.analysis import windows, indices, build
from backend.filters import REG, apply


def test_time():
    t = read(
        b"Time (ns),a min (V),a max (V)\n1700000000000000001,1,3\n1700000000000000002,2,6\n"
    )
    assert t.t[1] == 1e-9 and len(t.x) == 4
    assert list(t.x["a Midpoint (V)"]) == [2, 4]
    assert list(t.x["a Span (V)"]) == [2, 4]
    for unit, d in [("s", 1), ("ms", 0.001), ("us", 0.000001)]:
        assert read(f"Time ({unit}),v\n0,2\n1,3".encode()).t[1] == d
    assert (
        read(b"timestamp,x\n2024-01-02T00:00:00Z,5\n2024-01-02T00:00:01Z,7").t[1] == 1
    )


def test_policy():
    raw = b"Time,a\n2,1\n1,4\n1,6\n"
    assert read(raw).info["duplicates"] == 1
    assert list(read(raw, policy="last").x["a"]) == [6, 1]
    with pytest.raises(ValueError):
        read(raw, policy="error")


def test_windows():
    w = windows(np.array([0.0, 10, 1800, 5400]), np.array([1.0, 3.0, 9.0, 11.0]), 1800)
    assert w.valid.tolist() == [2, 1, 0, 1]
    assert w.variance[0] == 2 and w.variance[1:].isna().all()
    assert w.rms[0] == np.sqrt(5)


def test_rejection():
    y = np.r_[np.zeros(10), np.ones(10) * 10]
    z, a, p = apply("kalman", np.arange(20.0), y, dict(auto=False, limit=3), 1)
    assert a["rejected"].sum() == 2 and a["reacquired"][12] == 1
    assert np.isfinite(z).all()


def test_filters():
    t = np.arange(180.0)
    y = np.sin(t / 19)
    for f, (spec, _) in REG.items():
        params = {"auto": False, "cutoff": 0.1, "upper": 0.25}
        a = apply(f, t, y, params, 1)[0]
        assert np.isfinite(a).all()
        if spec["causal"]:
            b = apply(f, t, np.r_[y[:90], y[90:] + 10], params, 1)[0]
            np.testing.assert_allclose(a[:90], b[:90])
    y[60] = np.nan
    with pd.option_context("mode.copy_on_write", True):
        for f in REG:
            assert np.isnan(apply(f, t, y, params, 1)[0][60])


def test_decimation():
    y = np.zeros(5000)
    y[77] = 1
    y[202] = -1
    assert {77, 202}.issubset(indices(y, 0, len(y), 90))


@pytest.mark.skipif(not os.getenv("SIGNAL_REFERENCE"), reason="private fixture")
def test_six():
    d = read(Path(os.environ["SIGNAL_REFERENCE"]).read_bytes())
    assert len(d.x) == 24 and len(d.t) == 1433 and d.info["gaps"] == 2
    assert d.meta["S1.G.SG4.ain Midpoint (V)"]["constant"]
    cfg = dict(ids=list(d.x), window=30, params={}, filters=list(REG))
    r = build(d, cfg, lambda *_: None)
    assert not r["warnings"]
    ref = pd.read_csv(os.environ["SIGNAL_BASELINE"])
    for k, o in r["series"].items():
        m = d.meta[k]
        sub = ref[(ref.channel == m["stem"]) & (ref.element == m["kind"].lower())]
        np.testing.assert_allclose(
            o["stats"]["raw"].variance, sub.sample_variance_V2, atol=1e-28, rtol=1e-8
        )
    mv = build(d, dict(cfg, ids=[cfg["ids"][0]], mv=True, filters=[]), lambda *_: None)
    k = cfg["ids"][0]
    np.testing.assert_allclose(
        mv["series"][k]["stats"]["raw"].variance,
        r["series"][k]["stats"]["raw"].variance * 1e6,
    )


def test_unit_invariance():
    d = read(b"Time,s (V)\n0,1\n1,1.1\n2,1.12\n3,1.2\n")

    def run(mv):
        return build(
            d,
            dict(
                ids=list(d.x),
                window=30,
                mv=mv,
                filters=["kalman", "euro"],
                params={"kalman": {"auto": False}},
            ),
            lambda *_: None,
        )["series"]["s (V)"]

    a, b = run(False), run(True)
    for key, x in a["data"].items():
        np.testing.assert_allclose(x * 1000, b["data"][key])
        np.testing.assert_allclose(
            a["stats"][key].variance * 1e6, b["stats"][key].variance
        )
    assert windows(np.arange(10), np.full(10, 1.1), 60).variance[0] == 0
