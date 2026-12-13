from fastapi.testclient import TestClient
from backend.app import app
import time


def test_end_to_end():
    with TestClient(app) as c:
        assert (
            c.get("/api/meta", headers={"origin": "https://example.org"}).status_code
            == 403
        )

        def wait():
            for _ in range(400):
                r = c.get("/api/job").json()
                if r["done"]:
                    assert "error" not in r, r
                    return
                time.sleep(0.02)
            raise TimeoutError()

        csv = b"Time (ns),abc min (V),abc max (V)\n1797095207914000000,1.000,3\n1797095207914000001,2,4\n1797095207914000002,3,5\n"
        c.post("/api/open?name=test.csv", content=csv)
        wait()
        assert c.get("/api/meta").json()["rows"] == 3
        cfg = dict(ids=["abc Midpoint (V)"], window=30, filters=["ema"], params={})
        for _ in range(2):
            c.post("/api/run", json=cfg)
            wait()
        assert c.get("/api/report").json()["diag"][0]["cached"]
        assert "1797095207914000001" in c.get("/api/export/signals").text
        assert "1.000,3" in c.get("/api/export/original").text
        assert c.get("/api/chart").json()[0]["x"][1] == 1e-9
        for kind in ("performance", "events", "variance", "residuals"):
            assert c.get("/api/export/" + kind).text.count("\n") > 0
        c.post("/api/bench", json=dict(n=500, shape="Step", seed=99))
        wait()
        assert c.get("/api/meta").json()["generator"]["seed"] == 99
        assert c.get("/api/chart").status_code == 409
