#!/usr/bin/env python3
"""HTTP front for the agentic-robot daemon. No model. Run this on the Jetson.

GET  /frame                         stereo JPEG
POST /drive  {left, right, seconds} pulse, then stop
POST /stop
POST /grab                          runs CLAW_CLOSE_CMD
"""

import json
import os
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

BIN = os.environ.get("AGENTIC_ROBOT", "agentic-robot")
HOST = os.environ.get("ROBOT_DRIVE_HOST", "0.0.0.0")
PORT = int(os.environ.get("ROBOT_DRIVE_PORT", "8081"))
MAX_PULSE = 1.0
LOCK = threading.Lock()


def run(args, timeout=20):
    proc = subprocess.run(
        [BIN, *args],
        capture_output=True,
        text=True,
        timeout=timeout,
    )
    if proc.returncode != 0:
        detail = (proc.stderr or proc.stdout or "agentic-robot failed").strip()
        raise RuntimeError(detail)
    return proc.stdout


def clamp_speed(value):
    speed = float(value)
    if abs(speed) < 0.5:
        return 0.0
    return max(-1.0, min(1.0, speed))


def capture_bytes():
    path = run(["capture"]).strip().splitlines()[-1].strip()
    jpeg = Path(path)
    if not jpeg.is_file():
        raise RuntimeError(f"capture did not write {path}")
    return jpeg.read_bytes()


def pulse(left, right, seconds):
    left = clamp_speed(left)
    right = clamp_speed(right)
    seconds = max(0.0, min(MAX_PULSE, float(seconds)))
    with LOCK:
        if (left == 0.0 and right == 0.0) or seconds == 0.0:
            run(["stop"])
            return left, right, 0.0
        run(["drive", f"{left:.2f}", f"{right:.2f}"])
        time.sleep(seconds)
        run(["stop"])
    return left, right, seconds


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        print(f"{self.address_string()} {fmt % args}", flush=True)

    def _json(self, code, payload):
        body = json.dumps(payload).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _read_json(self):
        length = int(self.headers.get("Content-Length", "0") or 0)
        if length == 0:
            return {}
        return json.loads(self.rfile.read(length))

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        try:
            if path == "/frame":
                with LOCK:
                    data = capture_bytes()
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                return
            if path in ("/", "/health"):
                self._json(200, {"ok": True})
                return
            self._json(404, {"error": "not found"})
        except Exception as exc:
            self._json(500, {"error": str(exc)})

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        try:
            if path == "/drive":
                body = self._read_json()
                left, right, seconds = pulse(
                    body.get("left", 0),
                    body.get("right", 0),
                    body.get("seconds", 0.6),
                )
                self._json(
                    200,
                    {"left": left, "right": right, "seconds": seconds, "stopped": True},
                )
                return
            if path == "/stop":
                with LOCK:
                    run(["stop"])
                self._json(200, {"stopped": True})
                return
            if path == "/grab":
                command = os.environ.get("CLAW_CLOSE_CMD", "").strip()
                if not command:
                    self._json(409, {"error": "CLAW_CLOSE_CMD is not set"})
                    return
                with LOCK:
                    proc = subprocess.run(
                        command,
                        shell=True,
                        capture_output=True,
                        text=True,
                        timeout=15,
                    )
                if proc.returncode != 0:
                    detail = (proc.stderr or proc.stdout or "claw close failed").strip()
                    self._json(500, {"error": detail})
                    return
                self._json(200, {"closed": True})
                return
            self._json(404, {"error": "not found"})
        except Exception as exc:
            self._json(500, {"error": str(exc)})


def main():
    server = ThreadingHTTPServer((HOST, PORT), Handler)
    print(f"robot-drive on http://{HOST}:{PORT}", flush=True)
    server.serve_forever()


if __name__ == "__main__":
    main()
