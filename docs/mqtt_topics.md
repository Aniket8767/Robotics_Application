# MQTT topic and payload specification

Broker: Mosquitto inside the container. `localhost:1883` (MQTT) and `localhost:9001` (WebSockets).
All payloads are UTF-8 JSON. QoS 1. The prefix is configurable (`mqtt.topic_prefix`, default `tg200`).

## 1. Cyclic process data

### `tg200/pd/out` — commands to the gripper (ProcessDataOut)

```json
{"CmdClose": 1, "CmdOpen": 0, "seq": 17}
```
or the raw byte, if you want to work at bit level:
```json
{"raw": 1, "seq": 17}
```

* Signal names and bit positions come from the IODD (`CmdClose` = bit 0, `CmdOpen` = bit 1).
* `seq` is optional. It is echoed in the status as `cmd_seq`, so a client can tell which command a status answers.
* Commands are **level based**, like real IO-Link process data:

| CmdClose | CmdOpen | Result |
|---|---|---|
| 1 | 0 | close (or keep closed) |
| 0 | 1 | open (or keep open) |
| 0 | 0 | stop where you are (a held part stays clamped) |
| 1 | 1 | **rejected**: no motion, state kept, `command_rejected` event |

### `tg200/pd/in` — gripper status (ProcessDataIn), retained

```json
{"raw": 4, "bits": {"PartGripped": 0, "GripperOpen": 0, "GripperClosed": 1},
 "state": "CLOSED", "moving": false, "position": 0.0, "cmd_seq": 18,
 "command": {"CmdClose": 1, "CmdOpen": 0}, "GrippingForce": 60, "CycleCounter": 4,
 "stamp": 1765600001.73}
```

* Published on every change and at least once per second (heartbeat).
* `state`: `OPEN | CLOSING | GRIPPING | CLOSED | OPENING | STOPPED`.
* While travelling, all three bits are 0. They are only set when the fingers have settled.

| Situation | PartGripped | GripperOpen | GripperClosed |
|---|---|---|---|
| fully open | 0 | 1 | 0 |
| moving | 0 | 0 | 0 |
| holding a part | 1 | 0 | 0 |
| closed on nothing (**missed grasp**) | 0 | 0 | 1 |

## 2. Acyclic parameters

Address a parameter by **name** or by **IODD index** (both are read from the XML):
`tg200/param/GrippingForce/set` ≡ `tg200/param/64/set`.

| Topic | Payload |
|---|---|
| `tg200/param/<key>/set` | `{"value": 70, "request_id": "abc"}` (a bare `70` is also accepted) |
| `tg200/param/<key>/get` | `{"request_id": "abc"}` or empty |
| `tg200/param/response` | result of each get/set (below) |
| `tg200/param/<Name>` (retained) | current value, published at startup and after every change |

Success:
```json
{"request_id": "abc", "op": "set", "name": "GrippingForce", "index": 64, "access": "rw", "value": 70, "ok": true}
```
Rejected (read-only):
```json
{"request_id": "t1", "op": "set", "name": "CycleCounter", "index": 65, "access": "ro", "ok": false,
 "error": "Parameter 'CycleCounter' (index 65) is read-only (accessRights='ro')"}
```
Rejected (range, from `UIntegerT bitLength=8`):
```json
{"ok": false, "error": "Value 300 out of range for 'GrippingForce' (UIntegerT, 8 bit: 0..255)", "...": "..."}
```

| Parameter | Index | Access | Type | Default | Behaviour |
|---|---|---|---|---|---|
| GrippingForce | 64 | rw | UIntegerT 8 | 50 | stored and reported; reset by SystemCommand 130 |
| CycleCounter | 65 | ro | UIntegerT 32 | 0 | +1 per completed close (wraps at 2³²); a slip is not counted |

## 3. System command

`tg200/system_command` → `{"value": 130}`. This restores all **rw** parameters to their IODD defaults
(IODD text: *"Resets gripping force setting back to 50%."*). Only values listed in the IODD
(`StdSingleValueRef`) are accepted. Others produce a `command_rejected` event.

## 4. Events — `tg200/event`

```json
{"type": "missed_grasp", "message": "Gripper fully closed but PartGripped = 0 (no part detected)",
 "cmd_seq": null, "stamp": 1765600001.73}
```

| type | When |
|---|---|
| `part_gripped` | a close ended on a part |
| `missed_grasp` | a close ended fully closed without a part |
| `part_lost` | (simulation) the part slipped out |
| `command_rejected` | CmdClose and CmdOpen both 1, or an unsupported system command |
| `bad_payload` | not JSON, unknown signal name, raw value too large |
| `factory_reset` | SystemCommand 130 executed |
| `bridge_error` | unexpected internal error (the bridge keeps running) |

## 5. Device information — `tg200/device/info` (retained)

The layout the node parsed from the IODD, so any client can find bit positions without reading the XML:
```json
{"vendor": "TwoGrip Automation Inc.", "vendor_id": 999, "device_id": 5001, "product": "TwoGrip TG-200",
 "product_id": "TG-200",
 "process_data_out": {"CmdClose": {"bit_offset": 0, "subindex": 1, "label": "Command: Close Gripper"}, "...": {}},
 "process_data_in":  {"PartGripped": {"bit_offset": 0, "subindex": 1, "label": "Part Gripped"}, "...": {}},
 "parameters": {"GrippingForce": {"index": 64, "access": "rw", "datatype": "UIntegerT", "bit_length": 8, "default": 50}, "...": {}},
 "system_commands": [130]}
```

## 6. Availability — `tg200/bridge/online` (retained)

`"true"` after startup and `"false"` on clean shutdown. It is also set to `"false"` by the broker as the
**last-will** message if the node dies.

## 7. Simulation-only topics (would not exist with real hardware)

| Topic | Payload | Effect |
|---|---|---|
| `tg200/sim/grasp_outcomes` | `[false, true]` | queue the results of the next closes (true = a part is there) |
| `tg200/sim/drop_part` | `{}` | the held part slips → fingers close → `PartGripped=0`, `GripperClosed=1` |

## 8. Orchestrator state — `robot/pick_place/state` (retained)

```json
{"phase": "VERIFY_GRIP", "object": "box_2", "attempt": 1, "grip": "MISSED",
 "outcomes": {"box_1": "PLACED (attempts: 1)", "low_conf_box": "REJECTED - confidence 0.35 below threshold 0.70"},
 "stamp": 1765600003.1}
```
The same JSON is published on the ROS topic `/pick_place/state` (`std_msgs/String`).

## 9. 3D view data — `robot/sim/scene` (about 15 Hz, not retained)

Published by `pick_place_node` for the dashboard's 3D view (`web/robot3d.js`). All positions are in `base_link`,
in metres, rounded to 0.1 mm.

```json
{"frames": [{"p": [0.0, 0.0, 0.0], "x": [-1, 0, 0], "y": [0, -1, 0], "z": [0, 0, 1]}, "... 6 more: one per joint, the last is tool0"],
 "tcp": [0.401, 0.198, 0.181],
 "objects": [{"id": "box_1", "p": [0.401, 0.198, 0.181], "state": "held"},
             {"id": "low_conf_box", "p": [0.45, 0.0, 0.03], "state": "rejected"}]}
```

* `frames` are computed from the **real** `/joint_states` of the mock UR5e with the same kinematics the arm uses.
* `state`: `pending | active | held | placed | rejected | aborted`. A box without a position (the NaN "ghost") is left out.
* The simulated camera keeps reporting a box at its first spot, so the node remembers where a box was put down.
* `joints`: the 6 current joint angles (radians), used by the control sliders.
* `busy`: true while the robot is starting up, the demo is running or a manual command is executing.

## 10. Manual control — `robot/control/...` (dashboard "Manual control" panel)

| Topic | Payload | Effect |
|---|---|---|
| `robot/control/joints` | `{"positions": [1.0, -1.2, 1.4, -1.8, -1.5708, 0.0]}` | joint-space move (radians, order: shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3) |
| `robot/control/home` | `{}` | move to `pick_place.home_joints` |
| `robot/control/restart_demo` | `{}` | open the gripper, go home, re-queue the scripted grasp results, forget placed boxes and run the demo again |
| `robot/control/response` | `{"command": "joints", "ok": false, "detail": "pose would put the arm into the table (lowest point z = -0.496 m)"}` | answer to every command |

`pick_place_node` checks every command before the arm moves (`robotics_app/manual_control.py`):
6 finite numbers, every joint inside the UR5e limits, and no joint, flange or grasp point below the table.
It refuses all commands while the demo is running or the robot is still starting.
Manual control needs the container to stay up after the demo: start it with `EXIT_WHEN_DONE=false`.
The gripper buttons send the normal process data command on `tg200/pd/out` (section 1).
