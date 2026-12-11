#!/usr/bin/env python3
"""HTTP front for the agentic-robot daemon. No model. Run this on the Jetson.

OpenCV on the robot finds the cup box. The laptop only confirms the crop.

GET  /frame                         stereo JPEG
GET  /look                          left eye, box, and crop
POST /floor                         save this look as the empty floor
POST /drive  {left, right, seconds} pulse, then stop
POST /stop
POST /grab                          runs CLAW_CLOSE_CMD
"""

import base64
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
HSV_LO = (0, 0, 170)
HSV_HI = (180, 60, 255)
MIN_AREA = 0.02
FLOOR_PATH = Path(os.environ.get("FLOOR_JPEG", Path(__file__).with_name("floor.jpg")))
FLOOR_MASK = None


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


def left_eye(image):
    height, width = image.shape[:2]
    if width >= height * 2:
        return image[:, : width // 2]
    return image


def decode_eye(jpeg):
    import cv2
    import numpy as np

    image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise RuntimeError("frame was not a jpeg")
    return left_eye(image)


def bright_mask(eye):
    import cv2

    hsv = cv2.cvtColor(eye, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, HSV_LO, HSV_HI)
    mask[: eye.shape[0] // 3, :] = 0
    return mask


def drop_floor(mask, floor):
    if floor is None or floor.shape != mask.shape:
        return mask
    mask[floor > 0] = 0
    return mask


def load_floor():
    global FLOOR_MASK
    if not FLOOR_PATH.is_file():
        FLOOR_MASK = None
        return
    FLOOR_MASK = bright_mask(decode_eye(FLOOR_PATH.read_bytes()))


def save_floor():
    global FLOOR_MASK
    with LOCK:
        jpeg = capture_bytes()
    mask = bright_mask(decode_eye(jpeg))
    FLOOR_PATH.write_bytes(jpeg)
    FLOOR_MASK = mask
    return {
        "saved": True,
        "path": str(FLOOR_PATH),
        "bright": int((mask > 0).sum()),
    }


def find_box(eye):
    import cv2

    mask = drop_floor(bright_mask(eye), FLOOR_MASK)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    if cv2.contourArea(contour) < MIN_AREA * eye.shape[0] * eye.shape[1]:
        return None
    return cv2.boundingRect(contour)


def crop_box(eye, box, margin=12):
    x, y, w, h = box
    height, width = eye.shape[:2]
    x0 = max(0, x - margin)
    y0 = max(0, y - margin)
    x1 = min(width, x + w + margin)
    y1 = min(height, y + h + margin)
    return eye[y0:y1, x0:x1]


def encode_jpeg(image):
    import cv2

    ok, encoded = cv2.imencode(".jpg", image)
    if not ok:
        raise RuntimeError("could not encode the eye")
    return base64.b64encode(encoded.tobytes()).decode()


def detect(jpeg):
    import cv2

    eye = decode_eye(jpeg)
    box = find_box(eye)
    view = eye.copy()
    crop = None
    if box is not None:
        x, y, w, h = box
        cv2.rectangle(view, (x, y), (x + w, y + h), (0, 220, 0), 2)
        cv2.circle(view, (x + w // 2, y + h // 2), 4, (0, 220, 0), -1)
        crop = encode_jpeg(crop_box(eye, box))
    return {
        "width": int(eye.shape[1]),
        "height": int(eye.shape[0]),
        "box": [int(v) for v in box] if box is not None else None,
        "frame": encode_jpeg(view),
        "crop": crop,
    }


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
            if path == "/look":
                with LOCK:
                    jpeg = capture_bytes()
                self._json(200, detect(jpeg))
                return
            if path in ("/", "/health"):
                self._json(200, {"ok": True, "floor": FLOOR_MASK is not None})
                return
            self._json(404, {"error": "not found"})
        except Exception as exc:
            self._json(500, {"error": str(exc)})

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        try:
            if path == "/floor":
                self._json(200, save_floor())
                return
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
    load_floor()
    server = ThreadingHTTPServer((HOST, PORT), Handler)
    print(f"robot-drive on http://{HOST}:{PORT}", flush=True)
    server.serve_forever()


if __name__ == "__main__":
    main()
