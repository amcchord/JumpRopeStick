"""HTTP stub of the robot's WiFi API (``docs/protocol.md`` section 2.3), backed by a :class:`SimRobot`.

Used by the WiFi transport tests and by ``python -m jrs sim --http PORT``.
"""

from __future__ import annotations

import json
import threading
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any

from ..transport.wifi import pack_link, unpack_link
from .robot import SimRobot


class _Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    server: "_Server"

    def log_message(self, format: str, *args: Any) -> None:  # noqa: A002 - stdlib signature
        pass

    # ---- helpers ---------------------------------------------------------------
    def _send(self, status: int, body: bytes, ctype: str) -> None:
        self.send_response(status)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj: Any, status: int = 200) -> None:
        self._send(status, json.dumps(obj).encode(), "application/json")

    def _body(self) -> bytes:
        n = int(self.headers.get("Content-Length", "0") or 0)
        return self.rfile.read(n) if n else b""

    def _query(self) -> tuple[str, dict[str, str]]:
        parts = urllib.parse.urlsplit(self.path)
        return parts.path, {k: v[-1] for k, v in urllib.parse.parse_qs(parts.query).items()}

    # ---- routes ------------------------------------------------------------------
    def do_GET(self) -> None:  # noqa: N802 - stdlib naming
        robot = self.server.robot
        path, q = self._query()
        if path == "/api/info":
            info = robot.info_payload().to_dict()
            info.update({"wifi": {"connected": robot.wifi_on, "ip": "127.0.0.1"},
                         "ble": {"connected": robot.link_sink is not None}})
            self._json(info)
        elif path == "/api/telemetry":
            blob = robot.telemetry_blob(int(q.get("since", 0)), int(q.get("max", 0)))
            self._send(200, blob, "application/octet-stream")
        elif path == "/api/telemetry/schema":
            self._send(200, robot.schema.canonical_json().encode("ascii"), "application/json")
        elif path == "/api/events":
            self._json(robot.events_json(int(q.get("since", 0))))
        elif path == "/api/params":
            self._json(robot.params_json())
        else:
            self._json({"error": "not found"}, 404)

    def do_POST(self) -> None:  # noqa: N802
        robot = self.server.robot
        path, _ = self._query()
        body = self._body()
        if path == "/api/link":
            replies: list[bytes] = []
            try:
                for msg in unpack_link(body):
                    robot.handle(msg, reply=replies.append)
            except Exception as exc:
                self._json({"error": str(exc)}, 400)
                return
            self._send(200, pack_link(replies), "application/octet-stream")
        elif path == "/api/params":
            try:
                updates = json.loads(body or b"{}")
            except ValueError:
                self._json({"error": "bad json"}, 400)
                return
            out = []
            with robot._lock:
                for name, value in updates.items():
                    p = robot.params.by_name.get(name)
                    if p is not None:
                        robot.set_param(p.id, float(value))
                        out.append(name)
            self._json([p for p in robot.params_json() if p["name"] in out])
        elif path == "/api/ota":
            sha = self.headers.get("X-OTA-SHA256", "")
            if not sha:
                self._json({"ok": False, "error": "missing X-OTA-SHA256"}, 400)
                return
            ok, err = robot.http_ota(body, sha)
            self._json({"ok": True} if ok else {"ok": False, "error": err}, 200 if ok else 400)
        else:
            self._json({"error": "not found"}, 404)


class _Server(ThreadingHTTPServer):
    daemon_threads = True
    robot: SimRobot


class SimHttpServer:
    """``with SimHttpServer(robot) as srv: WifiTransport(srv.url)``."""

    def __init__(self, robot: SimRobot, host: str = "127.0.0.1", port: int = 0) -> None:
        self.robot = robot
        self.httpd = _Server((host, port), _Handler)
        self.httpd.robot = robot
        self._thread: threading.Thread | None = None

    @property
    def port(self) -> int:
        return self.httpd.server_address[1]

    @property
    def url(self) -> str:
        return f"http://127.0.0.1:{self.port}"

    def start(self) -> "SimHttpServer":
        self._thread = threading.Thread(target=self.httpd.serve_forever, name="jrs-sim-http", daemon=True)
        self._thread.start()
        return self

    def close(self) -> None:
        self.httpd.shutdown()
        self.httpd.server_close()
        if self._thread is not None:
            self._thread.join(timeout=1.0)

    def __enter__(self) -> "SimHttpServer":
        return self.start()

    def __exit__(self, *exc: object) -> None:
        self.close()
