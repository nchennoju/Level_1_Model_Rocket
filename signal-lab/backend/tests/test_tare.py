import pytest
import numpy as np
from backend.analysis import build, samples, tare_mean
from backend.cache import FilterCache
from backend.dataset import read


def test_tare():
    ds = read(b"Time (s),a (V),b (psi)\n0,9,4\n1,11,5\n2,,6\n3,16,7")
    a, b = ds.x
    cache = FilterCache()

    def run(tares):
        return build(
            ds,
            dict(
                ids=[a, b], filters=["ema"], params={}, window=1, mv=True, tares=tares
            ),
            lambda *_: None,
            cache,
        )

    original = run({})
    result = run({a: [0, 2], b: [2, 3]})
    s = result["series"][a]
    assert s["tare"]["count"] == 2 and s["tare"]["offset"] == 10
    np.testing.assert_allclose(s["data"]["raw"], [-1000, 1000, np.nan, 6000])
    np.testing.assert_allclose(
        s["data"]["ema"], original["series"][a]["data"]["ema"] - 10000
    )
    assert np.mean(result["series"][b]["data"]["raw"][2:]) == 0
    assert "a (V) | raw [mV] | tared" in samples(ds, result, 0, 4)
    assert run({a: [3, 3]})["series"][a]["data"]["raw"][3] == 0
    assert run({})["series"][a]["data"]["raw"][0] == 9000
    assert ds.x[a][0] == 9
    for interval in [[2, 2], [3, 2], [-1, 0], [1, 4]]:
        with pytest.raises(ValueError):
            tare_mean(ds, a, interval)
