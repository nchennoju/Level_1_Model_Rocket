"""Manual browser acceptance. No production dataset is included in the repo."""

import os, threading, socket
from pathlib import Path
import uvicorn
from playwright.sync_api import sync_playwright


def main():
    from backend.app import app

    sock = socket.socket()
    sock.bind(("127.0.0.1", 0))
    server = uvicorn.Server(uvicorn.Config(app, log_level="error"))
    thread = threading.Thread(
        target=server.run, kwargs={"sockets": [sock]}, daemon=True
    )
    thread.start()
    out = Path(os.environ.get("SIGNAL_OUTPUT", ".local"))
    out.mkdir(exist_ok=True)
    try:
        with sync_playwright() as pw:
            browser = pw.chromium.launch(channel="chrome", headless=True)
            page = browser.new_page(viewport={"width": 1540, "height": 920})
            page.set_default_timeout(18000)
            errors = []
            page.on("pageerror", lambda e: errors.append(str(e)))
            page.on(
                "console",
                lambda m: print("browser", m.text[:200]) if m.type == "error" else None,
            )
            external = []
            page.on(
                "request",
                lambda r: (
                    external.append(r.url)
                    if r.url.startswith("http")
                    and not r.url.startswith("http://127.0.0.1:")
                    else None
                ),
            )
            page.goto(f"http://127.0.0.1:{sock.getsockname()[1]}")
            page.locator("input[type=file]").first.set_input_files(
                os.environ["SIGNAL_REFERENCE"]
            )
            page.wait_for_selector(".js-plotly-plot .scatterlayer .trace")
            assert page.locator(".leaf").count() == 24
            page.wait_for_timeout(400)
            page.screenshot(path=str(out / "signals.png"))
            page.get_by_role("button", name="Tare", exact=True).click()
            page.get_by_label("Tare start").fill("0")
            page.get_by_label("Tare end").fill("600")
            page.get_by_role("button", name="Apply tare").click()
            page.get_by_role("button", name="Tare · 1", exact=True).wait_for()
            page.wait_for_timeout(500)
            page.screenshot(path=str(out / "tare.png"))
            page.get_by_role("button", name="Clear tare").click()
            page.get_by_role("button", name="Tare", exact=True).click()
            page.wait_for_timeout(400)
            with page.expect_download() as dl:
                page.get_by_role("button", name="HTML", exact=True).click()
            snapshot = browser.new_page()
            snapshot.on("pageerror", lambda e: print("Export error", str(e)))
            dl.value.save_as(out / "test-export.html")
            snapshot.goto((out / "test-export.html").resolve().as_uri())
            assert snapshot.title().startswith("Signal Lab")
            snapshot.wait_for_selector(".scatterlayer .trace")
            snapshot.close()
            page.get_by_role("button", name="Data Table").click()
            page.wait_for_selector("td")
            page.get_by_role("button", name="Next").click()
            page.get_by_text("101 – 300", exact=False).first.wait_for()
            page.get_by_role("button", name="Variance", exact=True).click()
            page.wait_for_selector(".js-plotly-plot .scatterlayer .trace")
            page.wait_for_timeout(300)
            page.screenshot(path=str(out / "variance.png"))
            page.locator("select").filter(
                has=page.locator("option[value='Heatmap'],option:text-is('Heatmap')")
            ).first.select_option(label="Heatmap")
            page.wait_for_selector(".heatmaplayer image")
            page.get_by_role("button", name="Statistics", exact=True).click()
            page.wait_for_selector("td")
            page.get_by_role("button", name="Residuals", exact=True).click()
            page.wait_for_selector(".scatterlayer .trace")
            page.get_by_role("button", name="Frequency Analysis").click()
            page.get_by_text("Irregular or missing", exact=False).first.wait_for()
            page.get_by_text("Linear resample").click()
            page.wait_for_selector(".scatterlayer .trace")
            page.get_by_role("button", name="Anomalies").click()
            page.wait_for_selector("td")
            page.locator("td").first.click()
            page.wait_for_timeout(500)
            page.screenshot(path=str(out / "anomalies.png"))
            page.get_by_role("button", name="Test bench").click()
            page.get_by_role("button", name="Generate signal").click()
            page.wait_for_selector(".scatterlayer .trace")
            page.get_by_text("Synthetic · Sine", exact=True).first.wait_for()
            page.wait_for_timeout(650)
            page.screenshot(path=str(out / "bench.png"))
            page.get_by_role("button", name="Tare", exact=True).click()
            page.wait_for_timeout(400)
            box = page.locator(".nsewdrag").first.bounding_box()
            page.mouse.move(box["x"] + 40, box["y"] + 45)
            page.mouse.down()
            page.mouse.move(box["x"] + 240, box["y"] + 45, steps=10)
            page.mouse.up()
            page.get_by_role("button", name="Apply tare").click(timeout=5000)
            page.get_by_role("button", name="Tare · 1", exact=True).wait_for()
            page.get_by_role("button", name="Export", exact=True).click()
            with page.expect_download() as session:
                page.get_by_role("button", name="Session JSON").click()
            session.value.save_as(out / "bench-session.json")
            page.reload()
            page.get_by_title("Settings", exact=True).click()
            page.locator('input[accept=".json"]').set_input_files(
                out / "bench-session.json"
            )
            page.wait_for_selector(".scatterlayer .trace")
            page.get_by_text("Synthetic · Sine", exact=True).first.wait_for()
            page.get_by_role("button", name="Tare · 1", exact=True).wait_for()
            page.wait_for_timeout(450)
            page.screenshot(path=str(out / "bench.png"))
            for fmt in ["PNG", "SVG"]:
                with page.expect_download() as art:
                    page.get_by_role("button", name=fmt, exact=True).click()
                assert art.value.path().stat().st_size > 1000
            assert not external, external
            assert not errors, errors
            print("Browser passed")
            browser.close()
    finally:
        server.should_exit = True
        thread.join(timeout=4)


if __name__ == "__main__":
    main()
