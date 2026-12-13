# Verification record

Everything below was executed on 2026-12-13 on Windows 11, using Docker Desktop (engine 29.10.1, WSL2 backend,
linux/amd64). Logs are saved in [`docs/evidence/`](evidence/) so you can check them yourself.

## 1. Executed in Docker (ROS 2 Lyrical)

| Check | Command | Result | Evidence |
|---|---|---|---|
| Image build + unit tests inside the Lyrical image | `docker build --progress=plain .` (test stage gates the build) | **88/88 passed**, all 15 scenarios PASS, `BUILD EXIT 0` | `build.log` |
| Image size | `docker image ls robotics-app:lyrical` | **1.38 GB** | `image-size.txt` |
| Full demo, one command | `python scripts/e2e_check.py demo` | **DEMO PASS**: container exit 0, all 14 log markers, no `[FATAL]` / "process has died" | `e2e-demo-1.log` |
| Demo run a second time | `python scripts/e2e_check.py demo --no-build` | **DEMO PASS**, `CycleCounter: 5` again (state does not leak between runs) | `e2e-demo-2.log` |
| Ctrl+C after startup (mid-cycle) | `python scripts/e2e_check.py shutdown` | **SHUTDOWN PASS**: stopped in about 1.8 s, exit 130, all 5 nodes "finished cleanly", the cycle in progress is aborted with "shutdown requested" | `e2e-shutdown.log` |
| Ctrl+C during startup | `python scripts/e2e_check.py shutdown --early` | **SHUTDOWN PASS** (about 1.4 s). The checker sends SIGINT as soon as the node processes have started and asserts the SIGINT comes before "All systems ready": in the log it lands while the controllers are still spawning | `e2e-shutdown-early.log` |
| Live MQTT edge cases (`mosquitto_pub` / `mosquitto_sub` in the container) | `python scripts/e2e_check.py edge` | **EDGE PASS 6/6**: conflict rejected (cmd_seq 900); CycleCounter write rejected (read-only); GrippingForce by index 64 → 80; 300 rejected (out of range); SystemCommand 130 → 50; device/info layout from the IODD | `e2e-edge.log` |
| Dashboard served | `curl http://localhost:8080/` | HTTP 200; WebSocket handshake on 9001 → `101 Switching Protocols` | (manual); on 2026-12-13 the dashboard was opened in a browser during a live run and showed the demo updating live (checked by the project owner) |
| 3D robot view data | `docker exec robotics_app mosquitto_sub -t robot/sim/scene -C 30` during a live run | 30 messages in about 2 s; 7 frames each; tool0 height changed from 0.18 m to 0.34 m while the arm moved; box states `active`/`pending` as expected. On 2026-12-13 the 3D view was opened in a browser during a live run and showed the arm, gripper and boxes moving (checked by the project owner) | (manual) |
| Manual control (live, `mosquitto_pub` on `robot/control/...`) | during the demo, then after it | refused while the demo ran ("the pick-and-place demo is running"); joint move → `motion ok`; pose into the table refused (lowest point z = -0.496 m); elbow 3.5 rad refused (outside limits); home → `motion ok`; restart → demo ran again with the same outcomes (box_1 placed, box_2 placed after 2 attempts, box_3 aborted). In headless Chrome (CDP script, fresh profile) on the panel: Shoulder slider to -20° refused with the reason shown and the slider snapped back; Base slider to 45° moved the arm on release; gripper Close/Open sent; Home → `home: OK - motion ok`; no JavaScript errors. On 2026-12-13 the panel was also used in a normal browser during a live run and worked (checked by the project owner) | (manual) |

Versions inside the image: Ubuntu 26.04.1 LTS, Python 3.14.4, ROS_DISTRO=lyrical, controller_manager 6.14.0,
joint_trajectory_controller 6.11.0, ur_description 4.4.1 (unpacked from the Lyrical .deb), Mosquitto 2.0.22,
paho-mqtt 2.1.0.

### Demo result (from `e2e-demo-1.log`)

```
  box_1          PLACED (attempts: 1)
  low_conf_box   REJECTED - confidence 0.35 below threshold 0.70
  ghost          REJECTED - camera marked detection as invalid
  far_box        REJECTED - out of reach: grasp point is 1.394 m from the shoulder (max 0.8 m)
  box_2          PLACED (attempts: 2)
  box_3          ABORTED - missed grasp - giving up after 2 attempts
  Gripper CycleCounter: 5   GrippingForce: 60
[entrypoint] finished (exit code 0)
```

## 2. Problems the Docker runs found (all fixed and re-verified)

| Problem | Cause | Fix |
|---|---|---|
| Container exited at once | `set -u` in the entrypoint + ROS `setup.bash` reads unset variables | `set +u` only while sourcing |
| `joint_trajectory_controller` failed: `joints` empty | ros2_control 6.x spawner does not receive controller params from the manager file | spawners get `--param-file controllers.yaml` |
| A failed demo still exited 0 | launch `Shutdown` always returns 0 | launch saves pick_place's exit code; the entrypoint returns it |
| FATAL `RCLError` on normal shutdown | context shut down while `spin()` was waiting | `run_node` treats only rclpy's shutdown errors (`RCLError`, `InvalidHandle`) as a normal exit and logs them at INFO; any other exception stays FATAL, exit 1 |
| Manual control looked broken in the browser: a Shoulder move was refused (into the table) but the sliders kept the refused pose; after updates Chrome could also reuse old cached page files | the slider range allowed impossible poses; `python3 -m http.server` sends no cache header | Shoulder slider limited to -180°..0°, sliders move the arm on release and jump back on a refusal, controls lock while the arm moves; dashboard served by `scripts/web_server.py` with `Cache-Control: no-store` |
| Dashboard outcome list never showed the last object's result (box_3 ABORTED) | the state was published just before the outcome was recorded, and never again | `pick_place_node` publishes the state once more after each object's outcome is recorded; checked live on MQTT |
| **Ctrl+C took 20 s and was SIGKILLed** | non-interactive bash starts `&` jobs with SIGINT *ignored* (`SigIgn 0x6`), so `ros2 launch` never saw Ctrl+C | `( trap - INT; exec ros2 launch ... ) &` |
| Abort logged "could not reach HOME" on Ctrl+C | stop-interrupted motion reported as a motion fault | reported as `shutdown requested` (unit test added) |
| `mosquitto_pub` / `mosquitto_sub` missing | they are in Ubuntu's `mosquitto-clients` package | package added |

## 3. Also executed (no Docker)

* Unit tests on Windows: `python scripts/run_tests.py` → 88/88.
* UR5e forward kinematics vs the URDF joint chain of `ur_description` 4.4.1 (200 random poses) and IK round trip.
* Gripper protocol over a real TCP MQTT broker (amqtt) with the real paho client.

## 4. Not verified

* **Pressing Ctrl+C by hand in an interactive `docker compose up` terminal.** The automated checks send the same
  SIGINT through `docker compose stop` (`stop_signal: SIGINT`), so tini → entrypoint → launch is the same path.
* No real UR5e, camera or IO-Link hardware. Everything is simulated by design.
