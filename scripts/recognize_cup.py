#!/usr/bin/env python3
"""Recognize a cup in an image and (optionally) drive the robot to pick it up.

Vision:  Lemonade server (OpenAI-compatible API) running Gemma-4-E4B-it-GGUF.
Robot:   robot-drive JSON REST API (see ../README.md).

The robot-drive contract that matters here:
  * each POST /drive request only lasts 500 ms — the target decays to zero
    after the deadline, so sustained motion needs the full command resent
    about every 100 ms while we still intend it;
  * every drive command carries all four axes (left, right, arm, gripper),
    each in [-1, +1]; zero = smooth stop on that axis;
  * POST /stop requests a smooth stop on all axes.

Usage:
    python3 recognize_cup.py photo.jpg
    python3 recognize_cup.py photo.jpg --drive \
        --robot http://192.168.1.42:8000/api/v1

Env: LEMONADE, ROBOT, LEMONADE_MODEL (all optional, see defaults below).
Stdlib only — no third-party dependencies.
"""

from __future__ import annotations

import argparse
import base64
import json
import mimetypes
import os
import re
import sys
import time
import urllib.error
import urllib.request

LEMONADE_URL = os.environ.get("LEMONADE", "http://127.0.0.1:13305/api/v1")
ROBOT_URL = os.environ.get("ROBOT", "http://127.0.0.1:8000/api/v1")
MODEL = os.environ.get("LEMONADE_MODEL", "Gemma-4-E4B-it-GGUF")

# Motion tuning. Keep pulses short and low-power until the first hardware
# check from the README is done.
RESEND_INTERVAL_S = 0.10  # robot-drive asks for ~100 ms retransmits
APPROACH_SPEED = 0.15  # track speed for closing in on the cup
TURN_SPEED = 0.10  # differential speed when aligning
ARM_SPEED = 0.10  # arm raise/lower speed
GRIP_SPEED = 0.15  # gripper close speed
APPROACH_S = 2.0
TURN_S = 0.5
LOWER_S = 1.0
GRIP_S = 1.0
RAISE_S = 1.5

RECOGNITION_PROMPT = (
    "Look carefully at this image. Is there a cup (drinking vessel) in it?\n"
    "Answer with ONLY a JSON object, no other text, in exactly this shape:\n"
    '{"cup": true|false, "confidence": <0.0-1.0>, '
    '"location": "left"|"center"|"right", "description": "<one short line>"}'
)


# ---------------------------------------------------------------------------
# HTTP helpers (stdlib only)
# ---------------------------------------------------------------------------


def _request(
    method: str, url: str, payload: dict | None = None, timeout: float = 60.0
) -> tuple[int, dict | str]:
    data = None
    headers = {}
    if payload is not None:
        data = json.dumps(payload).encode()
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            body = resp.read().decode()
            return resp.status, (json.loads(body) if body else {})
    except urllib.error.HTTPError as e:
        body = e.read().decode()
        try:
            return e.code, json.loads(body)
        except json.JSONDecodeError:
            return e.code, body
    except urllib.error.URLError as e:
        sys.exit(f"error: cannot reach {url} ({e.reason})")


def _post(url: str, payload: dict | None = None, timeout: float = 60.0):
    return _request("POST", url, payload, timeout)


def _get(url: str, timeout: float = 10.0):
    return _request("GET", url, None, timeout)


# ---------------------------------------------------------------------------
# Lemonade (vision)
# ---------------------------------------------------------------------------


def ask_vision(image_path: str, prompt: str) -> str:
    mime = mimetypes.guess_type(image_path)[0] or "image/jpeg"
    with open(image_path, "rb") as f:
        b64 = base64.b64encode(f.read()).decode()
    status, body = _post(
        f"{LEMONADE_URL}/chat/completions",
        {
            "model": MODEL,
            # Reasoning-capable Gemma spends tokens thinking before the final
            # answer, so give it room. The JSON is extracted from the text.
            "max_tokens": 1024,
            "messages": [
                {
                    "role": "user",
                    "content": [
                        {"type": "text", "text": prompt},
                        {
                            "type": "image_url",
                            "image_url": {"url": f"data:{mime};base64,{b64}"},
                        },
                    ],
                }
            ],
        },
    )
    if status != 200 or not isinstance(body, dict):
        sys.exit(f"error: lemonade returned {status}: {str(body)[:300]}")
    try:
        msg = body["choices"][0]["message"]
    except (KeyError, IndexError):
        sys.exit(f"error: unexpected lemonade response: {str(body)[:300]}")
    # Some Gemma builds put the answer in `content`, others leak it into
    # `reasoning_content`. Search both so extraction is reliable.
    parts = [msg.get("content") or "", msg.get("reasoning_content") or ""]
    return "\n".join(p for p in parts if p)


def recognize_cup(image_path: str) -> dict:
    raw = ask_vision(image_path, RECOGNITION_PROMPT)
    # The model may echo the requested shape in its reasoning and the final
    # answer may be truncated, so scan for the last valid JSON object that
    # looks like our result.
    decoder = json.JSONDecoder()
    result = None
    for start in re.finditer(r"\{", raw):
        try:
            obj, _ = decoder.raw_decode(raw[start.start() :])
        except json.JSONDecodeError:
            continue
        if isinstance(obj, dict) and "cup" in obj:
            result = obj
    if result is None:
        sys.exit(f"error: model did not return valid JSON. Raw reply:\n{raw}")
    # Normalize: booleans may come back as strings, location may be free text.
    result["cup"] = str(result.get("cup", False)).strip().lower() in (
        "true",
        "yes",
        "1",
    )
    try:
        result["confidence"] = max(0.0, min(1.0, float(result.get("confidence", 0.0))))
    except (TypeError, ValueError):
        result["confidence"] = 0.0
    loc = str(result.get("location", "center")).strip().lower()
    result["location"] = loc if loc in ("left", "center", "right") else "center"
    result["description"] = str(result.get("description", ""))
    return result


# ---------------------------------------------------------------------------
# robot-drive API
# ---------------------------------------------------------------------------


def robot_health() -> bool:
    status, body = _get(f"{ROBOT_URL}/health")
    ok = status == 200 and isinstance(body, dict) and body.get("status") == "ready"
    print(f"robot health: {'ready' if ok else f'NOT ready ({status}: {body})'}")
    return ok


def drive(
    left: float,
    right: float,
    arm: float,
    gripper: float,
    duration: float,
    label: str = "",
) -> None:
    """Hold a motion target for `duration` seconds, resending every ~100 ms."""
    cmd = {"left": left, "right": right, "arm": arm, "gripper": gripper}
    end = time.monotonic() + duration
    print(
        f"  drive [{label or 'hold'}] left={left:+.2f} right={right:+.2f} "
        f"arm={arm:+.2f} gripper={gripper:+.2f} for {duration:.1f}s"
    )
    while time.monotonic() < end:
        status, body = _post(f"{ROBOT_URL}/drive", cmd, timeout=5.0)
        if status == 202:
            pass  # accepted; fresh 500 ms deadline starts
        elif status == 409:
            pass  # still admitted from before; will re-send next tick
        else:
            sys.exit(f"error: robot /drive returned {status}: {str(body)[:300]}")
        time.sleep(RESEND_INTERVAL_S)
    stop_robot()


def stop_robot() -> None:
    status, body = _post(f"{ROBOT_URL}/stop", None, timeout=5.0)
    if status not in (200, 202):
        sys.exit(f"error: robot /stop returned {status}: {str(body)[:300]}")
    print("  stop: ok")


def pick_up_cup(location: str) -> None:
    """Conservative pick sequence: align, approach, lower, grip, raise."""
    if not robot_health():
        sys.exit("error: robot not healthy, aborting drive")
    try:
        # 1) align: differential turn toward where the cup was seen
        if location == "left":
            drive(-TURN_SPEED, +TURN_SPEED, 0, 0, TURN_S, "turn left")
        elif location == "right":
            drive(+TURN_SPEED, -TURN_SPEED, 0, 0, TURN_S, "turn right")
        # 2) approach
        drive(APPROACH_SPEED, APPROACH_SPEED, 0, 0, APPROACH_S, "approach")
        # 3) lower arm
        drive(0, 0, -ARM_SPEED, 0, LOWER_S, "lower arm")
        # 4) close gripper
        drive(0, 0, 0, GRIP_SPEED, GRIP_S, "close gripper")
        # 5) raise arm
        drive(0, 0, ARM_SPEED, GRIP_SPEED, RAISE_S, "raise arm")
    finally:
        stop_robot()


# ---------------------------------------------------------------------------


def main() -> None:
    global LEMONADE_URL, ROBOT_URL, MODEL
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("image", help="path to the image to evaluate")
    ap.add_argument(
        "--drive",
        action="store_true",
        help="actually command the robot (default: recognize only)",
    )
    ap.add_argument("--robot", default=ROBOT_URL, help="robot-drive base URL")
    ap.add_argument("--lemonade", default=LEMONADE_URL, help="lemonade base URL")
    ap.add_argument("--model", default=MODEL, help="model name served by lemonade")
    args = ap.parse_args()
    LEMONADE_URL, ROBOT_URL, MODEL = args.lemonade, args.robot, args.model

    print(f"evaluating {args.image} with {MODEL} @ {LEMONADE_URL}")
    result = recognize_cup(args.image)
    print(json.dumps(result, indent=2))

    if not result.get("cup"):
        print("no cup found.")
        return
    print(f"cup found ({result['location']}, confidence {result['confidence']})")
    if args.drive:
        print(
            "WARNING: commanding the robot. Make sure it is clear of "
            "obstructions and the power cutoff is within reach."
        )
        pick_up_cup(result["location"])
    else:
        print("recognition only — pass --drive to command the robot.")


if __name__ == "__main__":
    main()
