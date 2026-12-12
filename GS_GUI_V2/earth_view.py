from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import secrets
import threading



class EarthView:
    def __init__(self):
        self.points = deque(maxlen=3000)
        self.simulated = False
        self.future = []
        self.pink = []
        self.lock = threading.Lock()
        self.server = None

    def clear(self):
        with self.lock:
            self.points.clear()
            self.future = []
            self.pink = []
            self.simulated = False

    def open(self):
        if self.server is None:
            page = Path(__file__).with_name('earth.html').read_bytes()
            route = '/' + secrets.token_urlsafe(24) + '/'
            view = self

            class Handler(BaseHTTPRequestHandler):
                def log_message(self, *args):
                    pass

                def do_GET(self):
                    if self.headers.get('Host') != '127.0.0.1:' + str(self.server.server_port):
                        return self.send_error(403)
                    if self.path == route:
                        body, mime = page, 'text/html'
                    elif self.path == route + 'points':
                        with view.lock:
                            snapshot = dict(rows=list(view.points), simulated=view.simulated,
                                            future=view.future, pink=view.pink)
                        body, mime = json.dumps(snapshot).encode(), 'application/json'
                    else:
                        return self.send_error(404)
                    self.send_response(200)
                    self.send_header('Content-Type', mime + '; charset=utf-8')
                    self.send_header('Content-Length', str(len(body)))
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('Referrer-Policy', 'no-referrer')
                    self.end_headers()
                    self.wfile.write(body)

            self.server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
            self.url = f'http://127.0.0.1:{self.server.server_port}{route}'
            threading.Thread(target=self.server.serve_forever, daemon=True).start()
        return self.url

    def close(self):
        if self.server:
            self.server.shutdown()
            self.server.server_close()
            self.server = None
