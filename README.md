# robot-drive

A JSON REST API for driving a tracked robot and its DC arm and gripper motors from a VLA on the same Wi-Fi. The server uses the ramp controllers and PCA9685 driver from the pinned [robot-control 0.1.11 release](https://crates.io/crates/robot-control/0.1.11). The wiring follows its [four-motor example](https://docs.rs/crate/robot-control/0.1.11/source/examples/web_server_4m.rs).

| JSON field | Motor port | Positive power | Negative power |
| --- | --- | --- | --- |
| `left` | M4 | Left track forward | Reverse |
| `right` | M1 | Right track forward | Reverse |
| `arm` | M2 | Raise | Lower |
| `gripper` | M3 | Close | Open |

## Run

In Docker or on a Linux development machine, run the tests and start the simulator. Simulation runs both ramp controllers against a no-op board.

```sh
cargo test --locked
cargo run --locked -- --simulate
```

On the Jetson, use a current stable Rust toolchain, enable the board's I²C bus, and run as a user with read/write access to its device. Run one controller process per board. This command listens on all interfaces so the VLA can reach the robot.

```sh
cargo run --locked --release --features pca9685 -- --bind 0.0.0.0:8000
```

The default bind address is `127.0.0.1:8000`. The API assumes a trusted LAN and a single commanding client. Anyone who can reach the port can send motion commands. Use `--i2c-bus /dev/i2c-1` and `--i2c-address 0x60` to override the device and address if your wiring differs from those defaults. All four polarity factors default to +1. For example, `--factors=-1,1,1,1` reverses only the left track.

## Control from the VLA machine

Set `ROBOT` to the Jetson's Wi-Fi IP. Use `127.0.0.1` for the local simulator.

```sh
ROBOT=http://192.168.1.42:8000/api/v1
curl -i "$ROBOT/health"
curl -i -H 'Content-Type: application/json' -d '{"left":0.15,"right":0.15,"arm":0,"gripper":0}' "$ROBOT/drive"
curl -i -H 'Content-Type: application/json' -d '{"left":0,"right":0,"arm":0.1,"gripper":0}' "$ROBOT/drive"
curl -i -X POST "$ROBOT/stop"
```

| Endpoint | Contract |
| --- | --- |
| `GET /api/v1/health` | Returns 200 with `{"status":"ready"}` when both controllers accept commands. |
| `POST /api/v1/drive` | Send all four fields as finite numbers from −1 to +1. Each request replaces the complete power target. Zero requests a smooth stop on that axis. |
| `POST /api/v1/stop` | Empty body. Requests a smooth stop on all four axes. |

Drive and stop return **202** with `{"status":"accepted"}` when both controllers accept the target. Outputs ramp independently. The robot provides no position or end-stop feedback through this API.

**Each drive request lasts 500 ms**, measured from payload validation. When the deadline passes, both pairs ramp toward zero. For sustained motion, send the current full command about every 100 ms while the VLA still intends it. Send requests sequentially and discard stale decisions after a network interruption. A new accepted request starts a fresh deadline.

Malformed JSON returns 400, an unsupported content type returns 415, and missing, unknown or out-of-range fields return 422. A command that expires waiting for admission returns 409. A controller fault returns 503 with an `error` string. Inspect the board and restart the process after correcting a latched fault. Ctrl-C or SIGTERM joins both controllers and attempts to turn off all four outputs before exit.

## First hardware check

Lift the tracks and position the arm and gripper clear of their travel limits. Check health, then pulse one axis at a time at low power with the other three fields set to zero. Confirm the port and polarity against the table. Let one pulse expire, then repeat with an explicit stop. Keep the motor power cutoff within reach during this check.

## Camera snapshots

`GET /api/v1/camera/left` and `GET /api/v1/camera/right` return a single 640×360 JPEG. Each camera runs continuously and replaces its previous frame twice per second. Poll either endpoint at 1 Hz. The two images are sampled independently.

The Jetson capture pipeline uses GStreamer and the same Argus CSI mapping as the demo (left sensor 0, right sensor 1, 1280×720 NV12 at 30 fps). It scales the image with `nvvidconv` and JPEG-encodes the selected frames. OpenCV/CUDA is useful for local image processing. MediaMTX is useful when clients need continuous video. The snapshot API can run directly against the cameras. [Demo capture code](https://github.com/mischa-robots/vision-demo/blob/f26c06c349ec55a0b59f64bf3858346b2c0f7f38/stereo-depth/calibration/stereo_web_capture.py) · [Demo streaming configuration](https://github.com/mischa-robots/vision-demo/blob/f26c06c349ec55a0b59f64bf3858346b2c0f7f38/mediamtx/mediamtx_demo.yml)

On the Jetson, install the GStreamer headers used by the Rust bindings if needed, then build with both features. The CSI source requires the NVIDIA Argus and conversion plugins already used by the demo. Stop any demo publisher that has opened the same sensors before starting capture.

```sh
sudo apt install pkg-config libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev gstreamer1.0-plugins-base gstreamer1.0-plugins-good
cargo run --locked --release --features pca9685,cameras -- --bind 0.0.0.0:8000
```

From the VLA machine, using the same `ROBOT` base URL as above:

```sh
curl --fail --show-error -D left.headers "$ROBOT/camera/left" -o left.jpg
curl --fail --show-error "$ROBOT/camera/right" -o right.jpg
```

A 200 response has `Content-Type: image/jpeg`, `Cache-Control: no-store`, and `X-Frame-Age-Ms` giving elapsed time on the Jetson since the API received the JPEG. A frame aged two seconds or more, a warming or disconnected camera, or a build without the `cameras` feature yields 503 with a JSON error and `Retry-After: 1`. On 503, skip that observation. Each capture worker retries its own failed pipeline. The motor command lifetime remains 500 ms, so a client polling snapshots once per second should manage drive timing separately.

To exercise both endpoints on Linux with GStreamer test patterns and simulated motors:

```sh
cargo run --locked --features cameras -- --simulate --camera-source test
```

The left image shows a moving ball and the right image shows color bars. To check the actual Jetson cameras with simulated motors, use the same command with `--camera-source csi`.

## Python cup server (`drive_server.py`)

Cup API for the cup run. Runs on the Jetson, next to the Rust robot API above, which owns all four motors and both cameras. The brain is [AMD-VLA](https://github.com/R0607-AMD-Localhack/AMD-VLA) on the laptop: it calls `/look`, asks a local vision model whether the crop is a cup, and posts short pulses to `/drive`.

The Jetson does not run a model. The laptop only needs port 8081: this server takes the camera JPEG from the robot API, finds the cup, and clamps every pulse before it forwards it. The `agentic-robot` daemon is not used, and must not run, because it would open the same CSI sensors and the motor board.

### Run

```bash
cargo run --locked --release --features pca9685,cameras   # motors and cameras on :8000
python3 drive_server.py                                   # this API on :8081
```

`GET /health` on 8081 reports the robot API's motor health and the camera's frame age, and the server prints both at start. Keep the robot API on `127.0.0.1:8000` if nothing else needs it, or add `--bind 0.0.0.0:8000` for clients that poll the cameras directly.

Needs Python 3.7+ and the OpenCV Python bindings already on the Jetson (`python3 -c "import cv2"`). If they are missing: `sudo apt install python3-opencv`. Nothing else.

Open `http://<jetson>:8081/` for the stage page: the left eye with the box drawn, the laptop's log line, the cup / horizontal / distance fields, the last motor command, and a big STOP.

### Endpoints

| Method | Path | What it does |
| --- | --- | --- |
| GET | `/look` | Takes the `EYE` camera's JPEG from the robot API, waiting for one taken `SETTLE` seconds after the last stop, and finds the cup with OpenCV. Returns `box` `[x,y,w,h]` or `null`, `width`, `height`, `area`, `frame_age_ms`, `center`, `height_ratio`, `bottom`, `crop` (base64 JPEG for the model), `frame` (base64 eye with the box drawn). |
| GET | `/frame` | The newest `EYE` camera JPEG, as the robot API serves it. |
| GET | `/eye.jpg` | The last annotated eye. |
| GET | `/status` | Last look, last command, last laptop log line. |
| GET | `/health` | The robot API's motor health and the camera's frame age. 503 if either is not ready. |
| POST | `/drive` | `{"left", "right", "seconds"}`. Speeds under `DEAD_ZONE` (0.5) become stop, speeds are capped at `MAX_SPEED` (0.8), seconds at `MAX_PULSE` (1.0). Re-sends the target to the motor API every `RESEND` (0.1 s), because each motor command lasts 500 ms, then always stops. Returns the seconds actually driven. |
| POST | `/stop` | Smooth stop on all four motors. Cuts a running pulse short. |
| POST | `/grab` | Cuts a running pulse short, then closes the gripper (M3, positive power) at `GRIP_POWER` for `GRIP_SECONDS`, then stops. |
| POST | `/open` | Opens the gripper the same way, with negative power. |
| POST | `/floor` | On an empty lane: saves the eye's bright pixels so later looks ignore them. `DELETE /floor` forgets it. |
| POST | `/log` | `{"text", "cup", "horizontal", "distance"}` from the laptop. Shown on the page. |

### How the cup is found

The 640×360 `EYE` camera JPEG → HSV → keep bright, low-saturation pixels (`VAL_MIN` 140, `SAT_MAX` 75) → drop the top half (`TOP_CUT`) → drop saved floor highlights → open/close → largest contour. Under `MIN_AREA` (0.3% of the eye) there is no cup; over `MAX_AREA` (60%) it is glare. A 9 cm paper cup 1 m away is about 0.6% of the eye, so the cup is visible from the start line.

### Settings

| Env | Default | |
| --- | --- | --- |
| `PORT` / `HOST` | `8081` / `0.0.0.0` | |
| `EYE` | `left` | Which camera: `left` or `right`. |
| `ROBOT_API` | `http://127.0.0.1:8000/api/v1` | The Rust robot API, for motors and cameras. `MOTOR_API` is still read as a fallback. |
| `SETTLE`, `FRAME_WAIT` | `0.3`, `3.0` | A look only uses a frame taken `SETTLE` s after the last stop, and gives up with 503 after `FRAME_WAIT` s. The camera replaces its frame twice a second, so a look after a pulse takes up to about 0.8 s. |
| `RESEND` | `0.1` | Seconds between repeats of a held motor target. Keep it well under 0.5. |
| `GRIP_POWER`, `GRIP_SECONDS` | `0.6`, `1.2` | The API has no end-stop feedback, so the gripper runs for a fixed time. Tune on the robot. |
| `MAX_SPEED`, `DEAD_ZONE`, `MAX_PULSE` | `0.8`, `0.5`, `1.0` | |
| `VAL_MIN`, `SAT_MAX`, `TOP_CUT`, `MIN_AREA`, `MAX_AREA` | `140`, `75`, `0.5`, `0.003`, `0.6` | Tuned on the real robot in the hall: these boxed the cup under both cool and warm white balance, and a cup at the claw in its own shadow. With the old 170 and 60 the box went to bright walls and laptop screens. If the cup sits 1 m away on the floor, check that `TOP_CUT` does not cut its top. |
| `FLOOR_PATH`, `FLOOR_GROW` | `./floor_mask.png`, `15` | |

### Safety

Every pulse ends in a motor API `/stop`. If this server or the laptop dies mid-pulse, the motor API ramps to zero within 500 ms on its own. Robot API errors, motor or camera, return 503. Ctrl+C on the server stops all four motors. Keep the stage page STOP on a screen and a hand on the hardware stop.

## Real robot test

Run the stages in order. Each one checks one layer, so a failure points at that layer: motors and cameras in the Rust API, the 8081 server, vision, then the model loop.

### 0. Set up the Jetson (once)

```bash
sudo apt install pkg-config libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev gstreamer1.0-plugins-base gstreamer1.0-plugins-good
cd ~/robot-drive && git pull && cargo build --locked --release --features pca9685,cameras
python3 -c "import cv2, numpy; print(cv2.__version__)"     # if this fails: sudo apt install python3-opencv
ls -l /dev/i2c-1                                           # your user needs read/write access
```

Stop the `agentic-robot` daemon and any camera demo first. Either one holds the CSI sensors or the motor board.

### 1. Start the two processes

Use two terminals or tmux panes.

```bash
~/robot-drive/target/release/robot-drive --bind 0.0.0.0:8000   # motors and cameras
cd ~/robot-drive && python3 drive_server.py                    # :8081
```

The second one should print `motors ready, left camera frame … ms old`. If the camera says `NOT READY`, give it a few seconds to warm up and check `curl $R/health` again.

### 2. Motors, with the tracks lifted (on the Jetson)

Talk to the Rust API directly, so `drive_server.py` is not involved yet. Each command lasts 0.5 s, so `pulse` repeats it for about 1 s and then stops.

```bash
M=http://127.0.0.1:8000/api/v1
pulse() { for i in $(seq 10); do curl -s -o /dev/null -H 'Content-Type: application/json' -d "$1" $M/drive; sleep 0.1; done; curl -s -X POST $M/stop; echo; }
pulse '{"left":0.6,"right":0,"arm":0,"gripper":0}'     # left track forward
pulse '{"left":0,"right":0.6,"arm":0,"gripper":0}'     # right track forward
pulse '{"left":0,"right":0,"arm":0,"gripper":0.6}'     # claw closes
pulse '{"left":0,"right":0,"arm":0,"gripper":-0.6}'    # claw opens
```

Check each axis against the port table at the top. If one runs backwards, restart the Rust server with `--factors` (for example `--factors=1,1,1,-1` reverses the gripper). Keep a hand on the hardware stop.

### 3. The 8081 API from the laptop

```bash
R=http://<jetson-ip>:8081
curl $R/health                                                     # {"motors":{"status":"ready"},...}
curl -H 'Content-Type: application/json' -d '{"left":0.6,"right":0.6,"seconds":0.6}' $R/drive
curl -X POST $R/stop
curl -X POST $R/grab ; curl -X POST $R/open
```

Tune the claw here. Restart `drive_server.py` with, for example, `GRIP_SECONDS=0.8 GRIP_POWER=0.5` until it closes firmly on a cup without stalling for long. Check that it stays shut after the power drops.

### 4. Camera and cup detection

1. From the laptop, check the raw camera: `curl -o left.jpg http://<jetson-ip>:8000/api/v1/camera/left`. Then open `http://<jetson-ip>:8081/` for the stage page.
2. On an empty lane, run `curl -X POST $R/floor`.
3. Put the cup about 1 m away, run `curl $R/look | head -c 300`, and check the green box on the page. If the box lands on the wrong thing, adjust `VAL_MIN`, `SAT_MAX` or `TOP_CUT`.

### 5. Reach calibration (laptop, robot on the floor)

Start Lemonade with Gemma, then put the cup where the claw can just reach it.

```bash
cd AMD-VLA
ROBOT=$R python3 grab_cup.py --reach
export NEAR_H=… NEAR_BOTTOM=…               # the two values it prints
```

### 6. Full run

```bash
ROBOT=$R python3 grab_cup.py "Grab the cup."
```

Start with the cup a little left of center, about 1 m away. Keep a hand on the hardware stop and the stage page's STOP on screen. Each step prints a log line on the laptop and on the page. If the run ends with "Stopped after 20 looks", look at `last_eye.jpg` to see what the robot saw last.

## Demo run with `drive_server.py` on the laptop

`drive_server.py` does not have to run on the Jetson. With the robot API bound to the network (`--bind 0.0.0.0:8000`), the laptop can run it and reach the motors and cameras over Wi-Fi:

```bash
ROBOT_API=http://<jetson-ip>:8000/api/v1 HOST=127.0.0.1 python3 drive_server.py
```

The whole chain then runs from the laptop: robot camera → `drive_server.py` → OpenCV box. The stage page and STOP are at `http://127.0.0.1:8081/`.

### Pick the scene first

Do not run on a cluttered table. The detector keeps the biggest bright, low-saturation blob in the bottom two-thirds of the image, so on a table it boxes a bright wall, a laptop lid or the edge of a clear sign instead of the cup. The vision model rejects those crops, so the robot only turns and searches. The cup needs a darker, empty floor.

### What the run needs

1. **The robot on the floor**, with about 1.5 m of empty lane in front of it and no cup there yet.
2. **Lemonade with Gemma loaded** on the HX 370. Either point `grab_cup.py` on the laptop at it with `LEMONADE=http://<hx370-ip>:13305/api/v1`, or run `grab_cup.py` on the HX 370 with `ROBOT=http://<laptop-ip>:8081`. For the second option, start `drive_server.py` with `HOST=0.0.0.0` so the HX 370 can reach it.
3. **Someone at the robot** with a hand on the hardware stop, and the STOP page open on the laptop.

### Order

Check the camera with `GET /look` before each step that moves the robot.

1. `POST /floor` on the empty lane, so floor glare is ignored.
2. Place the cup about 1 m ahead and a little left. Check that `/look` puts the box on it.
3. Place the cup right in front of the claw, and run `grab_cup.py --reach` to set `NEAR_H` and `NEAR_BOTTOM`.
4. Send one test pulse at 0.6 for 0.6 s, to see how far one pulse moves the robot on the floor.
5. The full run: `grab_cup.py "Grab the cup."`
