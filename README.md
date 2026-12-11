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

## Python capture server

HTTP API for the tracked robot. This process runs on the Jetson, next to the `agentic-robot` daemon. It captures a frame, finds the cup with the OpenCV already installed on the robot, pulses the two tracks, stops, and closes the claw. It does not run a model.

The daemon already serves a dashboard on port 8080. This server uses port 8081.

```bash
# daemon first, on the Jetson
agentic-robot daemon

# then this API
CLAW_CLOSE_CMD='the command Mischa already uses' python3 drive_server.py
```

`CLAW_CLOSE_CMD` is the existing claw close. If it is unset, `POST /grab` refuses. The laptop cannot send a shell command.

| Call | Body | What it does |
| --- | --- | --- |
| `GET /frame` | | Stereo JPEG from `agentic-robot capture` |
| `GET /look` | | Left eye with the box drawn, plus `box` and `crop` |
| `POST /floor` | | Save this capture as the empty floor. Later looks drop those bright pixels |
| `POST /drive` | `{"left": 0.6, "right": 0.6, "seconds": 0.6}` | Pulse, then `stop`. `seconds` is capped at 1 |
| `POST /stop` | | `agentic-robot stop` |
| `POST /grab` | | Runs `CLAW_CLOSE_CMD` |

Speeds with absolute value under `0.5` are sent as stop. That matches the daemon dead zone on this robot. `AGENTIC_ROBOT` overrides the binary path. `ROBOT_DRIVE_PORT` overrides 8081. `FLOOR_JPEG` overrides the saved floor file, which defaults to `floor.jpg` next to this script. `GET /health` reports `"floor": true` after that file is loaded.

AMD-VLA on the laptop is the only client. It confirms the crop and decides the speeds.
