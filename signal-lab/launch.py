"""Start one loopback console, opening the browser after server startup."""

import socket
import threading
import time
import webbrowser
import uvicorn
from backend.app import app

if __name__ == "__main__":
    with socket.socket() as sock:
        try:
            sock.bind(("127.0.0.1", 8794))
        except OSError:
            sock.bind(("127.0.0.1", 0))
        address = f"http://127.0.0.1:{sock.getsockname()[1]}/"
        server = uvicorn.Server(uvicorn.Config(app, access_log=False))

        def open_browser():
            while not server.started:
                time.sleep(0.05)
            print(f"Signal Lab at {address}  |  Ctrl+C to stop")
            webbrowser.open(address)

        threading.Thread(target=open_browser, daemon=True).start()
        server.run(sockets=[sock])
