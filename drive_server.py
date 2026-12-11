#!/usr/bin/env python3
"""robot-drive: the body API for the cup run. Runs on the Jetson, beside the agentic-robot daemon.

The Jetson does not run a model. It captures the stereo frame through `agentic-robot capture`,
keeps the left eye, finds the bright low-saturation blob with OpenCV (the paper cup), and drives
the two tracks with short clamped pulses through `agentic-robot drive` / `agentic-robot stop`.

    python3 drive_server.py            # listens on 0.0.0.0:8081, daemon dashboard stays on 8080

Endpoints
    GET  /             one page: annotated eye, last status, STOP button
    GET  /frame        the stereo JPEG as captured
    GET  /look         JSON {box, width, height, crop, frame, area, ...} for the left eye
    GET  /eye.jpg      the last annotated eye from /look
    GET  /status       JSON of the last look, command and laptop log line
    POST /drive        {"left", "right", "seconds"} one pulse, then stop
    POST /stop         stop the tracks (also cuts a running pulse short)
    POST /grab         stop the tracks, then run CLAW_CLOSE_CMD once
    POST /open         run CLAW_OPEN_CMD once
    POST /floor        save the empty-lane eye; its bright pixels are ignored afterwards
    DELETE /floor      forget the saved floor
    POST /log          {"text": "...", ...} the laptop's log line, shown here and on the daemon dashboard

The laptop can never send a shell command: the claw commands come only from this machine's env.
"""

import base64
import json
import os
import shlex
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def env_float(name, default):
    try:
        return float(os.environ.get(name, default))
    except ValueError:
        return float(default)


HOST = os.environ.get("HOST", "0.0.0.0")
PORT = int(os.environ.get("PORT", "8081"))
AGENTIC_ROBOT = shlex.split(os.environ.get("AGENTIC_ROBOT", "agentic-robot"))
EYE = os.environ.get("EYE", "left").lower()  # which half of the stereo JPEG to keep

DEAD_ZONE = env_float("DEAD_ZONE", 0.5)  # |speed| below this is stop: a slow stall burns a motor
MAX_SPEED = env_float("MAX_SPEED", 0.8)
MAX_PULSE = env_float("MAX_PULSE", 1.0)  # seconds

SAT_MAX = int(env_float("SAT_MAX", 60))  # cup = low saturation ...
VAL_MIN = int(env_float("VAL_MIN", 170))  # ... and bright
TOP_CUT = env_float("TOP_CUT", 1 / 3)  # drop the top of the eye: ceiling, laptops, people
MIN_AREA = env_float("MIN_AREA", 0.003)  # below 0.3% of the eye: no cup (a 9 cm cup at 1 m is ~0.6%)
MAX_AREA = env_float("MAX_AREA", 0.6)  # bigger than this: glare or a wall, not a cup
CROP_PAD = env_float("CROP_PAD", 0.15)
FLOOR_GROW = int(env_float("FLOOR_GROW", 15))  # px to grow the saved floor highlights

CLAW_CLOSE_CMD = os.environ.get("CLAW_CLOSE_CMD", "").strip()
CLAW_OPEN_CMD = os.environ.get("CLAW_OPEN_CMD", "").strip()
CLAW_TIMEOUT = env_float("CLAW_TIMEOUT", 15)

FLOOR_PATH = os.environ.get("FLOOR_PATH", os.path.join(HERE, "floor_mask.png"))

motion_lock = threading.Lock()
stop_event = threading.Event()
state_lock = threading.Lock()
state = {
    "look": None,  # last /look summary (no images)
    "command": None,  # last motor command
    "log": None,  # last line from the laptop
    "eye_jpg": None,  # last annotated eye
}
floor_mask = None


# --- agentic-robot ---------------------------------------------------------------------------


def robot_cli(*args, timeout=10):
    cmd = AGENTIC_ROBOT + [str(a) for a in args]
    res = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    if res.returncode != 0:
        raise RuntimeError(f"{' '.join(cmd)} failed: {(res.stderr or res.stdout).strip()[:300]}")
    return res.stdout


def capture():
    """Return the stereo frame as a BGR image."""
    out = robot_cli("capture", timeout=15)
    lines = [line.strip() for line in out.splitlines() if line.strip()]
    if not lines:
        raise RuntimeError("agentic-robot capture printed no path")
    path = lines[-1]
    img = cv2.imread(path, cv2.IMREAD_COLOR)
    if img is None:
        raise RuntimeError(f"could not read frame {path}")
    return img, path


def eye_of(stereo):
    h, w = stereo.shape[:2]
    if w < 2 * h:  # already a single camera image
        return stereo
    half = w // 2
    return stereo[:, half:] if EYE == "right" else stereo[:, :half]


def set_command(text):
    with state_lock:
        state["command"] = {"text": text, "time": time.time()}


def stop_tracks():
    robot_cli("stop")
    set_command("stop")


def clamp_speed(v):
    v = float(v)
    if v != v or abs(v) < DEAD_ZONE:  # NaN or dead zone
        return 0.0
    return max(-MAX_SPEED, min(MAX_SPEED, v))


def drive_pulse(left, right, seconds):
    left, right = clamp_speed(left), clamp_speed(right)
    seconds = max(0.0, min(MAX_PULSE, float(seconds)))
    if (left == 0.0 and right == 0.0) or seconds == 0.0:
        stop_tracks()
        return {"left": 0.0, "right": 0.0, "seconds": 0.0}
    if not motion_lock.acquire(timeout=5):
        raise RuntimeError("another pulse is still running")
    try:
        stop_event.clear()
        robot_cli("drive", f"{left:.2f}", f"{right:.2f}")
        set_command(f"drive {left:.2f} {right:.2f} for {seconds:.2f}s")
        stop_event.wait(seconds)  # /stop cuts this short
    finally:
        try:
            stop_tracks()
        finally:
            motion_lock.release()
    return {"left": left, "right": right, "seconds": seconds}


def run_claw(cmd, name):
    if not cmd:
        raise PermissionError(f"{name} is not set on the Jetson")
    res = subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=CLAW_TIMEOUT)
    set_command(f"{name}: exit {res.returncode}")
    if res.returncode != 0:
        raise RuntimeError(f"{name} exited {res.returncode}: {(res.stderr or res.stdout).strip()[:300]}")
    return res.stdout.strip()[:300]


# --- vision ----------------------------------------------------------------------------------


def bright_mask(eye):
    hsv = cv2.cvtColor(eye, cv2.COLOR_BGR2HSV)
    lower = np.array([0, 0, VAL_MIN], dtype=np.uint8)
    upper = np.array([180, SAT_MAX, 255], dtype=np.uint8)
    return cv2.inRange(hsv, lower, upper)


def load_floor():
    global floor_mask
    if os.path.exists(FLOOR_PATH):
        floor_mask = cv2.imread(FLOOR_PATH, cv2.IMREAD_GRAYSCALE)


def save_floor(eye):
    global floor_mask
    mask = bright_mask(eye)
    if FLOOR_GROW > 0:
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * FLOOR_GROW + 1, 2 * FLOOR_GROW + 1))
        mask = cv2.dilate(mask, kernel)
    cv2.imwrite(FLOOR_PATH, mask)
    floor_mask = mask
    return int(np.count_nonzero(mask))


def find_cup(eye):
    """Largest bright, low-saturation blob below the top cut. Returns (box, area_ratio, mask)."""
    h, w = eye.shape[:2]
    mask = bright_mask(eye)
    mask[: int(h * TOP_CUT), :] = 0
    if floor_mask is not None and floor_mask.shape == mask.shape:
        mask[floor_mask > 0] = 0
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((11, 11), np.uint8))
    found = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    contours = found[0] if len(found) == 2 else found[1]  # OpenCV 3 vs 4
    eye_area = float(w * h)
    best, best_area = None, 0.0
    for c in contours:
        x, y, bw, bh = cv2.boundingRect(c)
        area = max(cv2.contourArea(c), 0.5 * bw * bh)  # cups with a printed band split the fill
        ratio = area / eye_area
        if ratio > MAX_AREA:
            continue
        if area > best_area:
            best, best_area = (int(x), int(y), int(bw), int(bh)), area
    ratio = best_area / eye_area
    if best is None or ratio < MIN_AREA:
        return None, ratio, mask
    return best, ratio, mask


def crop_of(eye, box):
    h, w = eye.shape[:2]
    x, y, bw, bh = box
    px, py = int(bw * CROP_PAD), int(bh * CROP_PAD)
    x0, y0 = max(0, x - px), max(0, y - py)
    x1, y1 = min(w, x + bw + px), min(h, y + bh + py)
    crop = eye[y0:y1, x0:x1]
    short = min(crop.shape[:2])
    if 0 < short < 160:  # small crops are hard for a 2B vision model; give it some pixels
        scale = 160.0 / short
        crop = cv2.resize(crop, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
    return crop


def annotate(eye, box, ratio):
    out = eye.copy()
    h, w = out.shape[:2]
    cut = int(h * TOP_CUT)
    cv2.line(out, (0, cut), (w, cut), (90, 90, 90), 1)
    if box:
        x, y, bw, bh = box
        cx, cy = x + bw // 2, y + bh // 2
        cv2.rectangle(out, (x, y), (x + bw, y + bh), (0, 255, 0), 3)
        cv2.circle(out, (cx, cy), 6, (0, 0, 255), -1)
        cv2.putText(out, f"{cx / w:.2f} h{bh / h:.2f} b{(y + bh) / h:.2f}", (x, max(20, y - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    else:
        cv2.putText(out, f"no cup ({ratio:.3f})", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    return out


def jpeg(img, quality=85):
    ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
    if not ok:
        raise RuntimeError("JPEG encode failed")
    return buf.tobytes()


def b64(data):
    return base64.b64encode(data).decode("ascii")


def look():
    stereo, path = capture()
    eye = eye_of(stereo)
    h, w = eye.shape[:2]
    box, ratio, _ = find_cup(eye)
    eye_jpg = jpeg(annotate(eye, box, ratio))
    summary = {
        "box": list(box) if box else None,
        "width": w,
        "height": h,
        "area": round(ratio, 4),
        "floor": floor_mask is not None,
        "source": path,
        "time": time.time(),
    }
    if box:
        x, y, bw, bh = box
        summary["center"] = round((x + bw / 2) / w, 3)
        summary["height_ratio"] = round(bh / h, 3)
        summary["bottom"] = round((y + bh) / h, 3)
    with state_lock:
        state["look"] = dict(summary)
        state["eye_jpg"] = eye_jpg
    summary["frame"] = b64(eye_jpg)
    summary["crop"] = b64(jpeg(crop_of(eye, box), 92)) if box else None
    return summary


# --- HTTP ------------------------------------------------------------------------------------

PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><title>robot-drive</title>
<style>
body{font-family:system-ui,sans-serif;background:#111;color:#eee;margin:0;padding:16px;display:flex;gap:24px;flex-wrap:wrap}
img{width:640px;max-width:100%;border:2px solid #333;background:#000}
#log{font-size:28px;font-weight:600;margin:8px 0 16px}
.f{font-size:22px;margin:4px 0}.f b{display:inline-block;width:130px;color:#999;font-weight:400}
button{font-size:40px;font-weight:700;padding:24px 64px;background:#d00;color:#fff;border:0;border-radius:12px;cursor:pointer;margin-top:24px}
</style></head><body>
<div><img id="eye" src="/eye.jpg" alt="left eye"></div>
<div style="min-width:320px">
  <div id="log">Waiting for the laptop.</div>
  <div class="f"><b>cup</b><span id="cup">-</span></div>
  <div class="f"><b>horizontal</b><span id="horizontal">-</span></div>
  <div class="f"><b>distance</b><span id="distance">-</span></div>
  <div class="f"><b>command</b><span id="command">-</span></div>
  <button onclick="fetch('/stop',{method:'POST'})">STOP</button>
</div>
<script>
async function tick(){
  try{
    const s=await (await fetch('/status')).json();
    const l=s.log||{};
    document.getElementById('log').textContent=l.text||'Waiting for the laptop.';
    for(const k of ['cup','horizontal','distance']) document.getElementById(k).textContent=(l[k]===undefined||l[k]===null)?'-':String(l[k]);
    document.getElementById('command').textContent=(s.command||{}).text||'-';
    document.getElementById('eye').src='/eye.jpg?t='+Date.now();
  }catch(e){}
}
setInterval(tick,700);tick();
</script></body></html>
"""


class Handler(BaseHTTPRequestHandler):
    server_version = "robot-drive/1.0"

    def log_message(self, fmt, *args):
        sys.stderr.write("%s %s\n" % (time.strftime("%H:%M:%S"), fmt % args))

    def send(self, code, body, ctype="application/json"):
        if isinstance(body, (dict, list)):
            body = json.dumps(body).encode()
        elif isinstance(body, str):
            body = body.encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def body_json(self):
        length = int(self.headers.get("Content-Length") or 0)
        if length <= 0:
            return {}
        if length > 64 * 1024:
            raise ValueError("body too large")
        data = json.loads(self.rfile.read(length) or b"{}")
        if not isinstance(data, dict):
            raise ValueError("body must be a JSON object")
        return data

    def route(self, method):
        path = self.path.split("?", 1)[0].rstrip("/") or "/"
        try:
            handler = ROUTES.get((method, path))
            if handler is None:
                return self.send(404, {"error": f"no route {method} {path}"})
            return handler(self)
        except PermissionError as exc:
            return self.send(403, {"error": str(exc)})
        except (ValueError, TypeError, KeyError) as exc:
            return self.send(400, {"error": str(exc)})
        except subprocess.TimeoutExpired as exc:
            return self.send(504, {"error": f"timed out: {exc}"})
        except Exception as exc:  # noqa: BLE001 - report every failure to the caller
            return self.send(500, {"error": str(exc)})

    def do_GET(self):
        self.route("GET")

    def do_POST(self):
        self.route("POST")

    def do_DELETE(self):
        self.route("DELETE")


def h_page(req):
    req.send(200, PAGE, "text/html; charset=utf-8")


def h_frame(req):
    stereo, _ = capture()
    req.send(200, jpeg(stereo, 90), "image/jpeg")


def h_look(req):
    req.send(200, look())


def h_eye(req):
    with state_lock:
        data = state["eye_jpg"]
    if data is None:
        return req.send(404, {"error": "no look yet"})
    req.send(200, data, "image/jpeg")


def h_status(req):
    with state_lock:
        req.send(200, {k: state[k] for k in ("look", "command", "log")})


def h_drive(req):
    body = req.body_json()
    sent = drive_pulse(body["left"], body["right"], body.get("seconds", 0.6))
    req.send(200, {"ok": True, **sent})


def h_stop(req):
    stop_event.set()
    stop_tracks()
    req.send(200, {"ok": True})


def h_grab(req):
    if not CLAW_CLOSE_CMD:
        raise PermissionError("CLAW_CLOSE_CMD is not set on the Jetson")
    stop_event.set()
    with motion_lock:
        stop_tracks()
    out = run_claw(CLAW_CLOSE_CMD, "CLAW_CLOSE_CMD")
    req.send(200, {"ok": True, "output": out})


def h_open(req):
    out = run_claw(CLAW_OPEN_CMD, "CLAW_OPEN_CMD")
    req.send(200, {"ok": True, "output": out})


def h_floor(req):
    stereo, _ = capture()
    pixels = save_floor(eye_of(stereo))
    req.send(200, {"ok": True, "ignored_pixels": pixels, "path": FLOOR_PATH})


def h_floor_clear(req):
    global floor_mask
    floor_mask = None
    if os.path.exists(FLOOR_PATH):
        os.remove(FLOOR_PATH)
    req.send(200, {"ok": True})


def h_log(req):
    body = req.body_json()
    text = str(body.get("text", ""))[:300]
    entry = {k: body[k] for k in ("cup", "horizontal", "distance") if k in body}
    entry.update({"text": text, "time": time.time()})
    with state_lock:
        state["log"] = entry
    print(f"laptop: {text}", flush=True)
    if text:
        try:
            robot_cli("log", text, timeout=5)  # also shows on the daemon dashboard (8080)
        except Exception:  # noqa: BLE001 - the dashboard log is best effort
            pass
    req.send(200, {"ok": True})


ROUTES = {
    ("GET", "/"): h_page,
    ("GET", "/frame"): h_frame,
    ("GET", "/look"): h_look,
    ("GET", "/eye.jpg"): h_eye,
    ("GET", "/status"): h_status,
    ("POST", "/drive"): h_drive,
    ("POST", "/stop"): h_stop,
    ("POST", "/grab"): h_grab,
    ("POST", "/open"): h_open,
    ("POST", "/floor"): h_floor,
    ("DELETE", "/floor"): h_floor_clear,
    ("POST", "/log"): h_log,
}


def main():
    load_floor()
    server = ThreadingHTTPServer((HOST, PORT), Handler)
    server.daemon_threads = True
    claw = "set" if CLAW_CLOSE_CMD else "NOT SET (POST /grab will refuse)"
    print(f"robot-drive on http://{HOST}:{PORT}  eye={EYE}  max speed {MAX_SPEED}  claw {claw}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        try:
            stop_tracks()
        except Exception:  # noqa: BLE001
            pass
        server.server_close()


if __name__ == "__main__":
    main()
