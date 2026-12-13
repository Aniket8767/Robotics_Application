"""SIMULATED TwoGrip TG-200 gripper (no real hardware is involved).

This class pretends to be the physical gripper. It understands the same
process data bits as the real device (layout read from the IODD file) and
models what a real parallel gripper does:

* Fingers travel over time (open_time_s / close_time_s), so status bits are
  only set when the travel is finished ("actuator settling").
* If a part is between the fingers, they stop on it: PartGripped = 1.
  If there is no part, they close fully: GripperClosed = 1, PartGripped = 0
  (this is the "missed grasp" situation).
* CmdClose = 1 and CmdOpen = 1 at the same time is rejected; the gripper
  holds its position so a part that is already held is not dropped.
* Parameters follow the IODD access rights (CycleCounter is read-only).

Whether a part is "really" there is a simulation input (see `grasp_script`).
In a real cell the physics decides; here a list of outcomes decides, so the
demo and tests are repeatable.
"""

from __future__ import annotations

import time
from collections import deque
from dataclasses import dataclass
from enum import Enum
from typing import Callable, Iterable

from .iodd_parser import IODDDevice

# Signal names the application relies on. Their bit positions come from the IODD.
REQUIRED_IN = ["PartGripped", "GripperOpen", "GripperClosed"]
REQUIRED_OUT = ["CmdClose", "CmdOpen"]

FULLY_OPEN = 1.0
FULLY_CLOSED = 0.0


class GripperState(str, Enum):
    OPEN = "OPEN"
    CLOSING = "CLOSING"
    GRIPPING = "GRIPPING"   # fingers stopped on a part
    CLOSED = "CLOSED"       # fingers fully closed, nothing inside
    OPENING = "OPENING"
    STOPPED = "STOPPED"     # stopped part-way (both commands 0 during travel)


@dataclass
class CommandResult:
    accepted: bool
    reason: str = ""


class SimulatedGripper:
    def __init__(
        self,
        device: IODDDevice,
        open_time_s: float = 0.8,
        close_time_s: float = 1.0,
        part_width_position: float = 0.35,
        default_part_present: bool = True,
        grasp_script: Iterable[bool] = (),
        clock: Callable[[], float] = time.monotonic,
    ):
        device.require_signals(REQUIRED_IN, REQUIRED_OUT)
        if open_time_s <= 0 or close_time_s <= 0:
            raise ValueError("open_time_s and close_time_s must be positive")
        self.device = device
        self.open_time_s = open_time_s
        self.close_time_s = close_time_s
        self.part_width_position = part_width_position
        self.default_part_present = default_part_present
        self._grasp_script: deque[bool] = deque(grasp_script)
        self._clock = clock

        # Finger opening: 1.0 = fully open, 0.0 = fully closed. Start open.
        self.position = FULLY_OPEN
        self.state = GripperState.OPEN
        self._target: float | None = None
        self._part_present = False     # is a part between the fingers right now?
        self._holding = False          # are the fingers clamped on that part?
        self._count_when_done = False  # count a cycle when the current close finishes
        self._last_update = clock()
        self.last_command = {"CmdClose": 0, "CmdOpen": 0}

        # Parameter values, initialised from the IODD defaults.
        self.param_values = {name: p.default for name, p in device.parameters.items()}

    # ------------------------------------------------------------------ #
    # Process data (cyclic)
    # ------------------------------------------------------------------ #
    def apply_command(self, raw: int) -> CommandResult:
        """Apply a ProcessDataOut byte. Bit positions come from the IODD."""
        self.update()
        bits = self.device.process_data_out.decode(raw)
        close, open_ = bits["CmdClose"], bits["CmdOpen"]

        if close and open_:
            # Conflict: do not move. Keep holding the part if we have one.
            self._target = None
            if self.state in (GripperState.CLOSING, GripperState.OPENING):
                self.state = GripperState.STOPPED
            return CommandResult(False, "CmdClose and CmdOpen are both 1: command rejected, gripper holds position")

        self.last_command = {"CmdClose": close, "CmdOpen": open_}
        if close:
            if self.state not in (GripperState.GRIPPING, GripperState.CLOSED, GripperState.CLOSING):
                self._start_close()
        elif open_:
            if self.state not in (GripperState.OPEN, GripperState.OPENING):
                self._start_open()
        else:
            # Both 0: stop where we are (a held part stays clamped).
            if self.state in (GripperState.CLOSING, GripperState.OPENING):
                self._target = None
                self.state = GripperState.STOPPED
        return CommandResult(True)

    def _start_close(self) -> None:
        # Decide (simulation input) whether a part is between the fingers.
        if self.position >= self.part_width_position:
            self._part_present = (self._grasp_script.popleft() if self._grasp_script
                                  else self.default_part_present)
        self._target = FULLY_CLOSED
        self._count_when_done = True
        self.state = GripperState.CLOSING

    def _start_open(self) -> None:
        self._holding = False
        self._target = FULLY_OPEN
        self.state = GripperState.OPENING

    def update(self) -> bool:
        """Advance finger travel to the current time. Returns True if the state changed."""
        now = self._clock()
        dt = max(0.0, now - self._last_update)
        self._last_update = now
        if self._target is None:
            return False

        before = self.state
        if self._target == FULLY_CLOSED:
            stop_at = self.part_width_position if self._part_present else FULLY_CLOSED
            self.position = max(stop_at, self.position - dt / self.close_time_s)
            if self.position <= stop_at:
                self._target = None
                self._holding = self._part_present
                self.state = GripperState.GRIPPING if self._holding else GripperState.CLOSED
                if self._count_when_done:        # a slip is not a new grip cycle
                    self._count_cycle()
                    self._count_when_done = False
        else:
            self.position = min(FULLY_OPEN, self.position + dt / self.open_time_s)
            if self._part_present and self.position > self.part_width_position + 0.05:
                self._part_present = False          # part released
            if self.position >= FULLY_OPEN:
                self._target = None
                self.state = GripperState.OPEN
        return self.state != before

    def _count_cycle(self) -> None:
        counter = self.device.find_parameter("CycleCounter")
        mask = (1 << counter.bit_length) - 1        # 32-bit wrap-around, from the IODD
        self.param_values[counter.name] = (self.param_values[counter.name] + 1) & mask

    def status_bits(self) -> dict[str, int]:
        return {
            "PartGripped": int(self.state == GripperState.GRIPPING),
            "GripperOpen": int(self.state == GripperState.OPEN),
            "GripperClosed": int(self.state == GripperState.CLOSED),
        }

    def status_raw(self) -> int:
        return self.device.process_data_in.encode(self.status_bits())

    @property
    def moving(self) -> bool:
        return self._target is not None

    # ------------------------------------------------------------------ #
    # Parameters (acyclic)
    # ------------------------------------------------------------------ #
    def read_param(self, key: str | int) -> int:
        param = self.device.find_parameter(key)
        return self.param_values[param.name]

    def write_param(self, key: str | int, value: object) -> int:
        """Raises AccessDeniedError for 'ro' parameters, ValueError for bad values."""
        param = self.device.find_parameter(key)
        self.param_values[param.name] = param.validate_write(value)
        return self.param_values[param.name]

    def system_command(self, value: int) -> None:
        """SystemCommand 130 = restore factory settings (writable params to IODD defaults)."""
        if value not in self.device.system_commands:
            raise ValueError(f"SystemCommand {value} not supported; IODD allows {list(self.device.system_commands)}")
        for name, param in self.device.parameters.items():
            if param.writable:
                self.param_values[name] = param.default

    # ------------------------------------------------------------------ #
    # Simulation-only controls (would not exist on real hardware)
    # ------------------------------------------------------------------ #
    def queue_grasp_outcomes(self, outcomes: Iterable[bool]) -> None:
        self._grasp_script.extend(outcomes)

    def drop_part(self) -> bool:
        """Simulate the part slipping out. Fingers then close fully (missed grip)."""
        self.update()
        if self.state != GripperState.GRIPPING:
            return False
        self._part_present = False
        self._holding = False
        self._target = FULLY_CLOSED
        self.state = GripperState.CLOSING
        self.position = self.part_width_position
        return True
