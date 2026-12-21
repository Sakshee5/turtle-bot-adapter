"""Read-only map panel served on loopback for Behavior Studio."""

import json
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib.resources import files
from threading import Thread


@contextmanager
def viewer(node, provider, port):
    page = files(__package__).joinpath("map.html").read_bytes()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            mime = "application/json"
            if self.path == "/":
                mime = "text/html; charset=utf-8"
                body = page
            elif self.path == "/map":
                body = json.dumps(node.grid).encode()
            elif self.path == "/state":
                op = provider.active
                body = json.dumps({
                    "pose": node.pose(),
                    "ready": node.client.server_is_ready(),
                    "goal": op.target if op else None,
                    "status": op.poll()["status"] if op else "idle",
                    "path": node.path if op and not op.finished.is_set() else [],
                }, allow_nan=False).encode()
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", mime)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    with ThreadingHTTPServer(("127.0.0.1", port), Handler) as server:
        worker = Thread(target=server.serve_forever, daemon=True)
        worker.start()
        try:
            yield f"http://127.0.0.1:{server.server_port}/"
        finally:
            server.shutdown()
            worker.join()
