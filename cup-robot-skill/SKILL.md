---
name: cup-robot
description: Recognize a cup in an image via the local Lemonade vision model and optionally
  drive the tracked robot to pick it up, using the robot-drive REST API.
license: MIT
version: 0.1.0
---

# Cup Robot

Use this when the user wants to check whether an image contains a cup, or wants
the tracked robot to find/approach/grasp a cup. The recognition + driving logic
lives in a ready-made script — always run the script, do not re-implement the
API calls by hand.

Script: `/home/klarabaldauf/Hackathon/Robot-drive/robot-drive/scripts/recognize_cup.py`

## Environment / endpoints

- Lemonade (vision model): `http://127.0.0.1:13305/api/v1`, model
  `Gemma-4-E4B-it-GGUF`. Pass `--model <name>` if a different model is loaded.
- Robot-drive API on the Jetson: set with `--robot http://<jetson-ip>:8000/api/v1`
  (or the `ROBOT` env var). Default is `http://127.0.0.1:8000/api/v1` (local simulator).

## Procedure

1. Identify the input image path. If the user attached an image, use the
   attachment's local file path; ask for a path if none is available.
2. Run recognition (safe, no motion):
   `python3 /home/klarabaldauf/Hackathon/Robot-drive/robot-drive/scripts/recognize_cup.py <image> [--robot ...] [--model ...]`
3. Report the JSON result: `cup`, `confidence`, `location`, `description`.
   If `cup` is false, say so and stop — do not drive the robot.
4. Drive the robot ONLY if the user explicitly asked the robot to act AND a cup
   was found. The script refuses to drive without the `--drive` flag; use:
   `python3 .../recognize_cup.py <image> --drive --robot http://<jetson-ip>:8000/api/v1`
   Before the FIRST drive in a session, check `curl http://<jetson-ip>:8000/api/v1/health`
   reports ready, and remind the user to keep the motor power cutoff within
   reach. The sequence is conservative (low speeds, ~5 s total).
5. What 'done' looks like: recognition mode = the JSON verdict is shown.
   Drive mode = the script printed each motion phase (align/approach/lower/
   grip/raise) followed by `stop: ok`, and no HTTP errors appeared.

## Notes / gotchas

- The robot-drive API holds each `/drive` target for only 500 ms; the script
  already retransmits every 100 ms — do not send your own drive requests.
- Motion command failures: 409 = still-admitted (script retries), 503 =
  controller fault — stop, report the `error` string, tell the user to
  inspect the board; do not retry in a loop.
- The model sometimes needs extra tokens for its reasoning step; the script
  handles that. If recognition returns "model did not return valid JSON",
  re-run once before reporting failure.
