"""Loopback-only static Cesium assets. No telemetry or filesystem routes."""

import mimetypes
import secrets
import threading
import zipfile
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit


class Assets:
    def __init__(self):
        self.bundle = zipfile.ZipFile(Path(__file__).with_name("cesium-1.124.zip"))
        self.bundle.getinfo("Cesium.js")
        token = "/" + secrets.token_hex(16) + "/"
        bundle = self.bundle
        page = Path(__file__).with_name("globe.html").read_bytes()

        class Static(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                path = urlsplit(self.path).path
                if self.headers.get(
                    "Host"
                ) != f"127.0.0.1:{self.server.server_port}" or not path.startswith(
                    token
                ):
                    return self.send_error(404)
                name = path[len(token) :]
                try:
                    body = page if not name else bundle.read(name)
                except KeyError:
                    return self.send_error(404)
                mime = {
                    ".js": "text/javascript",
                    ".css": "text/css",
                    ".wasm": "application/wasm",
                }.get(Path(name).suffix) or mimetypes.guess_type(name)[0]
                if not name:
                    mime = "text/html; charset=utf-8"
                self.send_response(200)
                self.send_header("Content-Type", mime or "application/octet-stream")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "private, max-age=86400")
                self.end_headers()
                try:
                    self.wfile.write(body)
                except ConnectionError:
                    pass

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Static)
        self.url = f"http://127.0.0.1:{self.server.server_port}{token}"
        threading.Thread(
            target=self.server.serve_forever,
            kwargs={"poll_interval": 0.05},
            daemon=True,
        ).start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.bundle.close()
