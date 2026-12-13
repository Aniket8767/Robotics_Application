# Docker Verification and Submission Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Prove the existing project really runs in Docker with one command on ROS 2 Lyrical: demo, edge cases and clean Ctrl+C. Fix whatever breaks, then package and push it for submission.

**Architecture:** The application (3 ROS 2 nodes, IODD parser, simulated UR5e/gripper/camera, 59 passing unit tests) already exists in `robotics_application/`. This plan adds one automated end-to-end checker (`scripts/e2e_check.py`). It drives `docker compose` and the in-container `mosquitto_pub`/`mosquitto_sub`, and asserts on the logs and exit codes. The plan then uses that checker to find and fix runtime problems, records real evidence and produces the Git history.

**Tech Stack:** Docker Desktop (WSL2 backend) + Docker Compose v2, ROS 2 Lyrical (`ros:lyrical-ros-core` / `ros-base`), Mosquitto 2, Python 3 stdlib (`subprocess`, `socket`, `re`) for the checker, pytest, Git.

**Spec:** `../Robotics Application Developer.md` (the assessment brief, next to the project folder). Supporting docs: `README.md`, `docs/architecture.md`, `docs/mqtt_topics.md`, `docs/VERIFICATION.md`.

## Global Constraints

- "When using ROS2, Lyrical should be used in any case." Base images stay `ros:lyrical-*`; never switch distro to fix a build.
- "Your complete code should run in one single command and in a docker." The command is `docker compose up --build`.
- "Ensure pressing `Ctrl+C` (or completing the demo run) shuts down child processes cleanly without hanging."
- "Parse `TwoGrip-TG200-IODD1.1.xml` directly rather than hardcoding bit offsets, subindices, or parameter indexes." Fixes must not add literal offsets or indexes to the code.
- "An extra credit will be given whose code is as small as possible in size when build is completed." Record the image size, and never add RViz, Gazebo or MoveIt to fix a problem.
- "Any additional files should be declared and a proper reason shall be given." Every new file goes in the README "Declared additional files" table.
- "History of your gitpush shall be recorded in a .txt file." `GIT_PUSH_HISTORY.txt` is generated from `git log` and never hand-written.
- "Push your project to a public GitHub repository."
- Simulation only: never claim a real UR5e or gripper is connected.
- Run everything from `robotics_application/` in PowerShell on Windows 11. The checker must work with the Windows `python` (no bash-only tooling on the host).

## Review Focus

1. **Host ports 1883 / 9001 / 8080 already in use** (another Mosquitto or dev server). Expected: a clear message naming the busy port before any build starts, not a cryptic Compose error. Pinned in Task 2 (`test_find_busy_ports_reports_bound_port`).
2. **Ctrl+C during startup** (before "All systems ready", while the controllers are still spawning). Expected: the container still stops within the 20 s grace period, with no hang or orphaned processes. Pinned in Task 4 (`shutdown --early`).
3. **Running the demo a second time** (`docker compose up` again on the existing container). Expected: an identical summary, including `CycleCounter: 5`, because broker persistence is off and the gripper restarts from IODD defaults. Pinned in Task 3 (demo run twice).
4. **Clone on Windows with `core.autocrlf=true`.** Expected: the image still builds and the entrypoint still runs (CRLF stripped). Pinned in Task 7 (fresh-clone build with autocrlf=true).
5. **Detection or state text containing HTML in the dashboard** (for example an object id `<img src=x onerror=alert(1)>`). Expected: shown as plain text and never executed. Pinned in Task 5.

---

## File Structure

| File | Status | Responsibility |
|---|---|---|
| `scripts/e2e_check.py` | Create | End-to-end checker with modes `demo`, `shutdown`, `edge`; pure helpers `find_missing_markers`, `find_busy_ports` |
| `tests/test_e2e_helpers.py` | Create | Unit tests for the two pure helpers (no Docker) |
| `docs/evidence/` | Create (generated) | Captured logs: `e2e-demo-1.log`, `e2e-demo-2.log`, `e2e-shutdown.log`, `e2e-shutdown-early.log`, `e2e-edge.log`, `build.log`, `image-size.txt` |
| `Dockerfile`, `launch/robotics.launch.py`, `config/*.yaml`, `config/mosquitto.conf`, `scripts/entrypoint.sh`, `robotics_app/*.py` | Modify only if a check fails | Runtime fixes (Task 3 table) |
| `web/index.html` | Modify | Render all MQTT-provided text via `textContent` |
| `docs/VERIFICATION.md`, `README.md` | Modify | Replace "not executed" with real evidence; real expected output; declare new files |
| `GIT_PUSH_HISTORY.txt` | Regenerate | From `git log` / `git reflog` after the push |
| `../Robotics_Application_Developer_Complete.zip` | Regenerate | Final package |

---

### Task 1: Docker environment and Git baseline

**Files:**
- Create: `.git/` (via `git init`)
- Modify: none

**Interfaces:**
- Consumes: the existing project tree.
- Produces: a working `docker` CLI, and a `main` branch whose history follows `docs/GIT_GUIDE.md` §3 (commits 1–9). Later tasks add commits on top.

- [ ] **Step 1: Install Docker Desktop (human action).** Download it from docker.com and keep "Use WSL 2 based engine". Reboot if asked, start Docker Desktop and wait for "Engine running". In Settings → Resources, give WSL at least 4 GB RAM.

- [ ] **Step 2: Verify Docker works**

Run: `docker version --format "{{.Server.Version}} {{.Server.Os}}/{{.Server.Arch}}"` then `docker run --rm hello-world`
Expected: a version like `29.x linux/amd64`, then "Hello from Docker!".

- [ ] **Step 3: Configure Git line endings and create the repository**

Run: `git config --global core.autocrlf input` then `git init -b main` in `robotics_application/`
Expected: `git status` lists the project files, and none of `.venv/`, `__pycache__/`, `*.zip`.

- [ ] **Step 4: Make commits 1–9 exactly as listed in `docs/GIT_GUIDE.md` §3** (copy the `git add` / `git commit` pairs). Before commit 9, also `git add docs/superpowers/`.

- [ ] **Step 5: Verify history and line endings**

Run: `git log --oneline` and `git ls-files --eol scripts/entrypoint.sh`
Expected: 9 commits; the entrypoint shows `i/lf`.

---

### Task 2: End-to-end checker helpers (pure, unit-tested)

**Files:**
- Create: `scripts/e2e_check.py`
- Test: `tests/test_e2e_helpers.py`

**Interfaces:**
- Consumes: nothing.
- Produces (used by Tasks 3–5):
  - `DEMO_MARKERS: list[str]`: regexes that must all match the demo log (values below).
  - `find_missing_markers(log_text: str, markers: list[str]) -> list[str]`: the patterns that do not match (`re.search`, `re.MULTILINE`).
  - `find_busy_ports(ports: list[int], host: str = "127.0.0.1") -> list[int]`: the ports where `socket.bind((host, port))` raises `OSError`.
  - `PORTS = [1883, 9001, 8080]`.

`DEMO_MARKERS` (exact; these match the strings already logged by the code):
```python
DEMO_MARKERS = [
    r"Loaded IODD TwoGrip-TG200-IODD1\.1\.xml",
    r"ProcessDataOut \(8 bit\): CmdClose=bit0, CmdOpen=bit1",
    r"ProcessDataIn \(8 bit\): PartGripped=bit0, GripperOpen=bit1, GripperClosed=bit2",
    r"Set GrippingForce \(index 64\) -> OK value=60",
    r"Write to CycleCounter correctly rejected",
    r"MISSED GRASP on box_2",
    r"box_1\s+PLACED \(attempts: 1\)",
    r"low_conf_box\s+REJECTED - confidence",
    r"ghost\s+REJECTED - camera marked detection as invalid",
    r"far_box\s+REJECTED - out of reach",
    r"box_2\s+PLACED \(attempts: 2\)",
    r"box_3\s+ABORTED - missed grasp - giving up after 2 attempts",
    r"Gripper CycleCounter: 5\s+GrippingForce: 60",
    r"\[entrypoint\] finished \(exit code 0\)",
]
```

- [ ] **Step 1: Write the failing tests** in `tests/test_e2e_helpers.py`. Import the module with `importlib.util.spec_from_file_location("e2e_check", ROOT / "scripts" / "e2e_check.py")`, because `scripts/` is not a package.

```python
def test_all_markers_found_in_sample_log():
    sample = "\n".join([
        "[INFO] [gripper_iodd_node]: Loaded IODD TwoGrip-TG200-IODD1.1.xml: TwoGrip TG-200",
        "  ProcessDataOut (8 bit): CmdClose=bit0, CmdOpen=bit1",
        "  ProcessDataIn (8 bit): PartGripped=bit0, GripperOpen=bit1, GripperClosed=bit2",
        "Set GrippingForce (index 64) -> OK value=60",
        "Write to CycleCounter correctly rejected: read-only",
        "MISSED GRASP on box_2: GripperClosed=1 but PartGripped=0",
        " box_1          PLACED (attempts: 1)",
        " low_conf_box   REJECTED - confidence 0.35 below threshold 0.70",
        " ghost          REJECTED - camera marked detection as invalid",
        " far_box        REJECTED - out of reach: grasp point is 1.393 m",
        " box_2          PLACED (attempts: 2)",
        " box_3          ABORTED - missed grasp - giving up after 2 attempts",
        " Gripper CycleCounter: 5   GrippingForce: 60",
        "[entrypoint] finished (exit code 0)",
    ])
    assert e2e.find_missing_markers(sample, e2e.DEMO_MARKERS) == []

def test_missing_marker_is_reported():
    assert e2e.find_missing_markers("box_1  PLACED (attempts: 2)", [r"box_1\s+PLACED \(attempts: 1\)"]) \
        == [r"box_1\s+PLACED \(attempts: 1\)"]

def test_find_busy_ports_reports_bound_port():
    s = socket.socket(); s.bind(("127.0.0.1", 0)); s.listen(1)
    busy = s.getsockname()[1]
    try:
        assert e2e.find_busy_ports([busy]) == [busy]
    finally:
        s.close()
    assert e2e.find_busy_ports([busy]) == []
```

- [ ] **Step 2: Run them to see them fail**

Run: `.venv\Scripts\python -m pytest tests/test_e2e_helpers.py -v`
Expected: FAIL (`e2e_check.py` does not exist).

- [ ] **Step 3: Create `scripts/e2e_check.py`** with the module docstring, `PORTS`, `DEMO_MARKERS`, `find_missing_markers` and `find_busy_ports` as specified. Leave `main()` with an `argparse` subcommand stub for `demo|shutdown|edge` that Tasks 3–5 fill in. Stdlib only.

- [ ] **Step 4: Run the tests to see them pass**

Run: `.venv\Scripts\python -m pytest tests/test_e2e_helpers.py -v`, then `.venv\Scripts\python scripts/run_tests.py`
Expected: 3 passed; the full suite shows 62/62 and all 15 scenarios PASS. Note that `tests/` is copied into the Docker test stage, so this test must not import Docker or need a network.

- [ ] **Step 5: Commit**

```bash
git add scripts/e2e_check.py tests/test_e2e_helpers.py
git commit -m "test(e2e): marker and port pre-flight helpers for the docker end-to-end checker"
```

---

### Task 3: Build the image, run the demo, fix runtime failures

**Files:**
- Modify: `scripts/e2e_check.py` (implement `demo` mode)
- Modify only on failure: see the fix table in Step 4
- Create (generated): `docs/evidence/build.log`, `docs/evidence/image-size.txt`, `docs/evidence/e2e-demo-1.log`, `docs/evidence/e2e-demo-2.log`

**Interfaces:**
- Consumes: `DEMO_MARKERS`, `find_missing_markers`, `find_busy_ports`, `PORTS` (Task 2).
- Produces: `run_demo(log_path: Path, build: bool) -> int` (0 = pass), and CLI `python scripts/e2e_check.py demo [--no-build] [--log PATH]`.

`run_demo` behaviour:
1. `find_busy_ports(PORTS)`. If any are busy, print `Port(s) {list} already in use - stop the other program or edit docker-compose.yml` and return 2.
2. Run `docker compose up [--build] --abort-on-container-exit --exit-code-from robotics` with env `EXIT_WHEN_DONE=true`, `timeout=900`, combined stdout/stderr written to `log_path`.
3. Pass when the Compose exit code is 0 **and** `find_missing_markers` is empty. Print each missing marker.

- [ ] **Step 1: Build and capture the log**

Run: `docker compose build --progress=plain 2>&1 | Tee-Object docs/evidence/build.log`
Expected: the test stage prints the 15-row table with every row `PASS`, plus `62/62 passed`, and the build ends `naming to docker.io/library/robotics-app:lyrical`.

- [ ] **Step 2: Record the image size**

Run: `docker image ls robotics-app:lyrical --format "{{.Repository}}:{{.Tag}} {{.Size}}" | Out-File -Encoding utf8 docs/evidence/image-size.txt`
Expected: one line. Note the value for the README; there is no hard limit, but it should be well under 2 GB.

- [ ] **Step 3: Implement `run_demo` in `scripts/e2e_check.py` and run it**

Run: `.venv\Scripts\python scripts/e2e_check.py demo --no-build --log docs/evidence/e2e-demo-1.log`
Expected: `DEMO PASS` and exit code 0.

- [ ] **Step 4: If Step 1 or Step 3 fails, apply the matching fix and repeat Steps 1–3.** One fix per commit. Do not change anything that is not failing.

| Symptom in the log | Fix |
|---|---|
| `Unable to locate package ros-lyrical-…` in the runtime stage | That package is in the ros-base layer: add the missing name to the runtime `apt-get install` list (look it up in the build stage with `apt-cache policy`); never change the distro |
| `apt-get download` error about `_apt` sandbox | Warning only; if it is fatal, add `chown -R _apt /tmp/ur` before the download |
| controller_manager waits forever for `robot_description` | In `launch/robotics.launch.py` also pass `{"robot_description": robot_description}` in the `ros2_control_node` `parameters` list |
| spawner: `unrecognized arguments: --controller-manager-timeout` | Replace it with `--switch-timeout 60`; if that is also unknown, remove the flag |
| `Package 'ur_description' not found` / xacro `find` fails | The deb extraction path is wrong: `ls /opt/ros/lyrical/share/ament_index/resource_index/packages/ur_description` in the image; fix the `COPY --from=build` source path |
| xacro error about a missing `config/<type>` or `meshes` file | Keep that path in the Dockerfile prune step (narrow the `rm -rf`) |
| `Trajectory failed: … error_code` / `AttributeError` on the result | In `robotics_app/ur5e_arm.py`, read `wrapped.result.error_code` per the Lyrical `control_msgs` definition (`ros2 interface show control_msgs/action/FollowJointTrajectory`) |
| Goal rejected: start state deviates / path tolerance | In `config/controllers.yaml` set `constraints.goal_time: 0.0` and add per-joint `goal: 0.05` |
| Mosquitto: `Error: Unable to drop privileges` | Add `user root` to `config/mosquitto.conf` (container only; note it in the README) |
| `No gripper status on MQTT` with the broker up | Check the `gripper_iodd_node` FATAL line; usually a missing apt Python module, so add `python3-<name>` to the runtime install |
| A marker is missing but the behaviour is correct | Fix the log text in code to match the documented README output, not the marker |

- [ ] **Step 5: Run the demo a second time (Review Focus 3)**

Run: `.venv\Scripts\python scripts/e2e_check.py demo --no-build --log docs/evidence/e2e-demo-2.log`
Expected: `DEMO PASS` again, with `Gripper CycleCounter: 5` (not 10).

- [ ] **Step 6: Commit**

```bash
git add scripts/e2e_check.py docs/evidence/ Dockerfile launch config robotics_app scripts/entrypoint.sh
git commit -m "test(e2e): docker demo check passes twice; runtime fixes for Lyrical"
```

---

### Task 4: Clean shutdown checks (Ctrl+C)

**Files:**
- Modify: `scripts/e2e_check.py` (implement `shutdown` mode)
- Modify only on failure: `scripts/entrypoint.sh`, `robotics_app/pick_place_node.py`, `robotics_app/ros_helpers.py`
- Create (generated): `docs/evidence/e2e-shutdown.log`, `docs/evidence/e2e-shutdown-early.log`

**Interfaces:**
- Consumes: `PORTS`, `find_busy_ports` (Task 2).
- Produces: `run_shutdown(log_path: Path, early: bool) -> int`, and CLI `python scripts/e2e_check.py shutdown [--early] [--log PATH]`.

`run_shutdown` behaviour:
1. Port pre-flight as in Task 3.
2. `docker compose up -d` with `EXIT_WHEN_DONE=false`.
3. If `early` is false, poll `docker logs robotics_app` every 1 s, for up to 180 s, until it contains `All systems ready`. If `early` is true, wait exactly 5 s.
4. Time `docker compose stop -t 20`. That sends `SIGINT`, because `stop_signal: SIGINT` is set in `docker-compose.yml`.
5. Save `docker logs robotics_app` to `log_path`. Pass when:
   - the stop took < 20 s (no SIGKILL),
   - the log contains `[entrypoint] clean shutdown complete`,
   - `docker inspect -f "{{.State.ExitCode}}" robotics_app` is `130`,
   - and `docker top` / `ps` is not needed, because the container no longer runs.

- [ ] **Step 1: Implement `run_shutdown` and run the normal case**

Run: `.venv\Scripts\python scripts/e2e_check.py shutdown --log docs/evidence/e2e-shutdown.log`
Expected: `SHUTDOWN PASS (stopped in N.N s)` with N < 20.

- [ ] **Step 2: Run the early case (Review Focus 2)**

Run: `.venv\Scripts\python scripts/e2e_check.py shutdown --early --log docs/evidence/e2e-shutdown-early.log`
Expected: `SHUTDOWN PASS`.

- [ ] **Step 3: Check interactive Ctrl+C by hand once.** Run `docker compose up` (with `$env:EXIT_WHEN_DONE="false"`), wait for `All systems ready`, then press Ctrl+C **once**.
Expected: `[entrypoint] SIGINT received …` then `[entrypoint] clean shutdown complete`, and the prompt returns in under 20 s with no "Killing" line.

- [ ] **Step 4: If any check fails:**
  - Timeout with the log missing `SIGINT received`: the signal is not reaching bash. Check that `ENTRYPOINT` is the tini exec form.
  - `SIGINT received` but it hangs in `wait $LAUNCH_PID`: run `docker exec robotics_app ps -ef` during the hang to find the stuck node, then fix its shutdown path. The pick_place worker must exit on `stop_event`; `MqttClient.close()` must not block.

  Repeat Steps 1–3 after each fix.

- [ ] **Step 5: Commit**

```bash
git add scripts/e2e_check.py docs/evidence/
git commit -m "test(e2e): SIGINT shutdown verified after startup and during startup"
```

---

### Task 5: Live MQTT edge cases and dashboard hardening

**Files:**
- Modify: `scripts/e2e_check.py` (implement `edge` mode)
- Modify: `web/index.html`
- Create (generated): `docs/evidence/e2e-edge.log`

**Interfaces:**
- Consumes: the topics and payloads in `docs/mqtt_topics.md`; `PORTS`, `find_busy_ports`.
- Produces: `run_edge(log_path: Path) -> int`, and CLI `python scripts/e2e_check.py edge [--log PATH]`.

`run_edge` behaviour:
- Start with `docker compose up -d` (`EXIT_WHEN_DONE=false`) and wait for `All systems ready`.
- For each case, start `docker exec robotics_app mosquitto_sub -t <topic> -C 1 -W 10` (Popen), sleep 0.5 s, run `docker exec robotics_app mosquitto_pub -t <topic> -m '<json>'`, then read the JSON line and check it.
- Always `docker compose stop -t 20` at the end. Write all request/response pairs to the log.

| # | Publish topic → payload | Listen on | Assert |
|---|---|---|---|
| 1 | `tg200/pd/out` → `{"CmdClose":1,"CmdOpen":1,"seq":900}` | `tg200/event` | `type == "command_rejected"` and `cmd_seq == 900` |
| 2 | `tg200/param/CycleCounter/set` → `{"value":0,"request_id":"t1"}` | `tg200/param/response` | `ok is False` and `"read-only" in error` |
| 3 | `tg200/param/64/set` → `{"value":80,"request_id":"t2"}` | `tg200/param/response` | `ok is True`, `name == "GrippingForce"`, `value == 80` |
| 4 | `tg200/param/GrippingForce/set` → `{"value":300,"request_id":"t3"}` | `tg200/param/response` | `ok is False` and `"out of range" in error` |
| 5 | `tg200/system_command` → `{"value":130}` | `tg200/param/GrippingForce` | `value == 50` (skip the retained message: use `-C 2` and take the second) |
| 6 | (none) | `tg200/device/info` (retained) | `process_data_in.GripperClosed.bit_offset == 2` and `parameters.CycleCounter.access == "ro"` |

- [ ] **Step 1: Implement `run_edge` and run it**

Run: `.venv\Scripts\python scripts/e2e_check.py edge --log docs/evidence/e2e-edge.log`
Expected: 6 lines `EDGE n PASS`, then `EDGE PASS`.

- [ ] **Step 2: Harden the dashboard (Review Focus 5).** In `web/index.html`, replace every `innerHTML` assignment built from MQTT data (`bits`, `outcomes`) with DOM nodes filled via `textContent`. The only remaining `innerHTML` use is `= ""` to clear a container.

- [ ] **Step 3: Verify the dashboard by hand.** Run `docker compose up` (`EXIT_WHEN_DONE=false`) and open http://localhost:8080. The LEDs, CycleCounter and phase should update live. Then run
`docker exec robotics_app mosquitto_pub -r -t robot/pick_place/state -m '{"phase":"IDLE","object":"<img src=x onerror=alert(1)>","outcomes":{"<b>x</b>":"PLACED"}}'`
Expected: the literal text `<img src=x onerror=alert(1)>` and `<b>x</b>` appear, with no alert and no bold text.

- [ ] **Step 4: Rebuild and run the demo again** (the web file is baked into the image)

Run: `.venv\Scripts\python scripts/e2e_check.py demo --log docs/evidence/e2e-demo-1.log`
Expected: `DEMO PASS`.

- [ ] **Step 5: Commit**

```bash
git add scripts/e2e_check.py web/index.html docs/evidence/
git commit -m "test(e2e): live MQTT edge cases in the container; dashboard renders MQTT text safely"
```

---

### Task 6: Documentation from real evidence

**Files:**
- Modify: `docs/VERIFICATION.md`, `README.md`

**Interfaces:**
- Consumes: `docs/evidence/*` (Tasks 3–5).
- Produces: documentation with no unverified claims.

- [ ] **Step 1: Rewrite the "NOT executed here" section of `docs/VERIFICATION.md`** as "Executed in Docker". Give one row per evidence file: the command, the date, and the PASS line. Include the measured image size, Docker Desktop version and test count (62). Remove the "points to watch" list once they are verified, and keep a row for anything still unverified.

- [ ] **Step 2: Update `README.md`:**
  - In §8, replace the illustrative block with an excerpt from `docs/evidence/e2e-demo-1.log`, and remove the "not captured" sentence.
  - In §7, add the image size.
  - In §9.1, change the test counts to 62.
  - In §9, add a "9.4 Automated Docker checks" subsection listing the three `e2e_check.py` commands.
  - In the "Declared additional files" table, add rows for `scripts/e2e_check.py` (automated end-to-end verification) and `docs/evidence/` (captured run logs as proof).
  - Document any fix from Task 3 that changed behaviour, for example `user root` in Mosquitto.

- [ ] **Step 3: Check that no stale claims remain**

Run: `Select-String -Path README.md,docs\*.md -Pattern "not been run","not captured","59/59","59 tests","59 passing"`
Expected: no matches.

- [ ] **Step 4: Commit**

```bash
git add README.md docs/VERIFICATION.md
git commit -m "docs: verification and README updated with real docker evidence"
```

---

### Task 7: Fresh-clone check, push, push history, ZIP

**Files:**
- Regenerate: `GIT_PUSH_HISTORY.txt`, `../Robotics_Application_Developer_Complete.zip`

**Interfaces:**
- Consumes: the finished repository from Tasks 1–6.
- Produces: a public GitHub repository and the final ZIP.

- [ ] **Step 1: Create the public GitHub repository (human action).** On github.com create `ur5e-iodd-pick-place`, Public, with no README. Then:

Run: `git remote add origin https://github.com/<user>/ur5e-iodd-pick-place.git` then `git push -u origin main`
Expected: `branch 'main' set up to track 'origin/main'`.

- [ ] **Step 2: Clone with CRLF conversion and build from scratch (Review Focus 4)**

Run in `$env:TEMP`: `git -c core.autocrlf=true clone https://github.com/<user>/ur5e-iodd-pick-place.git clonecheck`, then in `clonecheck`: `docker compose build --no-cache` and `python scripts/e2e_check.py demo --no-build --log $env:TEMP\clone-demo.log`
Expected: the build succeeds and `DEMO PASS` is printed.

- [ ] **Step 3: Regenerate the push history from Git (never by hand)**

Run: `git log --date=iso --pretty=format:"%h | %ad | %an | %s" > GIT_PUSH_HISTORY.txt` then `git reflog show origin/main --date=iso >> GIT_PUSH_HISTORY.txt`, then commit (`docs: record git push history`) and `git push`.
Expected: the file lists every commit and does not contain the word "placeholder".

- [ ] **Step 4: Rebuild the ZIP from the committed tree**

Run: `git archive --format=zip --prefix=robotics_application/ -o ..\Robotics_Application_Developer_Complete.zip HEAD`
Expected: the ZIP contains `GIT_PUSH_HISTORY.txt`, `scripts/e2e_check.py` and `docs/evidence/`, and does not contain `.venv/` or `__pycache__/`. Check with `tar -tf ..\Robotics_Application_Developer_Complete.zip | Select-String ".venv|__pycache__"`, which must print nothing.

- [ ] **Step 5: Submit.** Send the repository URL to Eduplus or the email address named in the brief.
