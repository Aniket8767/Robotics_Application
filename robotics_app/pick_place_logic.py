"""The pick-and-place sequence as a plain Python state machine.

    HOME -> PRE_GRASP -> GRASP -> CLOSE -> VERIFY_GRIP -> LIFT -> PLACE -> OPEN -> RETREAT -> HOME

The arm and the gripper are passed in as objects (see the `Arm` and `Gripper`
protocols). In the real application they are the UR5e trajectory controller
and the MQTT gripper client; in the tests they are simple fakes. This is why
every failure path can be tested without ROS.

Missed-grasp rule (from the assessment):
  If the gripper closes but PartGripped stays 0 - or the part is lost at ANY
  later point while carrying it - the robot must not carry an empty gripper
  to the drop location. It stops, reopens, logs the event, moves clear and
  retries. If the last attempt also fails, it aborts safely and goes HOME.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass, field
from enum import Enum
from typing import Callable, Protocol

from .gripper_client import GripResult

Point = tuple[float, float, float]


class Phase(str, Enum):
    IDLE = "IDLE"
    HOME = "HOME"
    PRE_GRASP = "PRE_GRASP"
    GRASP = "GRASP"
    CLOSE = "CLOSE"
    VERIFY_GRIP = "VERIFY_GRIP"
    LIFT = "LIFT"
    PLACE = "PLACE"
    OPEN = "OPEN"
    RETREAT = "RETREAT"
    RECOVER = "RECOVER"     # after a missed grasp / lost part: reopen and move clear
    ABORTED = "ABORTED"
    DONE = "DONE"


class MoveResult(str, Enum):
    OK = "OK"
    FAILED = "FAILED"             # no IK solution, controller error, timeout
    INTERRUPTED = "INTERRUPTED"   # stopped because abort_if() became True


class Arm(Protocol):
    def move_home(self) -> MoveResult: ...
    def move_tool_to(self, xyz: Point, yaw: float = 0.0,
                     abort_if: Callable[[], bool] | None = None) -> MoveResult: ...


class Gripper(Protocol):
    def close(self, timeout_s: float = 5.0) -> GripResult: ...
    def open(self, timeout_s: float = 5.0) -> bool: ...
    def part_gripped(self) -> bool: ...


@dataclass
class SequenceConfig:
    place_position: Point = (0.15, 0.45, 0.05)   # where the part is put down (base_link)
    tcp_offset: float = 0.15                      # tool0 -> fingertip
    approach_height: float = 0.10                 # pre-grasp / pre-place height
    lift_height: float = 0.20                     # how high to lift the part
    max_attempts: int = 2                         # 1 try + 1 retry
    gripper_timeout_s: float = 5.0


@dataclass
class CycleResult:
    obj_id: str
    success: bool
    attempts: int
    reason: str
    log: list[str] = field(default_factory=list)


class _Abort(Exception):
    """Internal: stop the cycle and go to the safe ABORTED handling."""


class _Retry(Exception):
    """Internal: this attempt failed in a recoverable way; try again."""


class PickPlaceSequencer:
    def __init__(self, arm: Arm, gripper: Gripper, cfg: SequenceConfig,
                 logger: logging.Logger | None = None,
                 on_phase: Callable[[Phase, dict], None] | None = None,
                 should_stop: Callable[[], bool] = lambda: False):
        self.arm = arm
        self.gripper = gripper
        self.cfg = cfg
        self.log = logger or logging.getLogger("pick_place")
        self.on_phase = on_phase or (lambda phase, info: None)
        self.should_stop = should_stop
        self.phase = Phase.IDLE
        self._notes: list[str] = []
        self._obj_id = ""
        self._attempt = 0

    # ------------------------------------------------------------------ #
    def run(self, obj_id: str, get_target: Callable[[], Point | None], yaw: float = 0.0) -> CycleResult:
        """Run one full pick-and-place cycle for one object.

        get_target() returns the latest object position in base_link (or None
        if the object is no longer detected). It is called again on each retry.
        """
        self._notes, self._obj_id, self._attempt = [], obj_id, 0
        try:
            self._set(Phase.HOME)
            self._move_home_or_abort()
            if not self.gripper.open(self.cfg.gripper_timeout_s):
                raise _Abort("gripper did not report GripperOpen")

            last_reason = ""
            for attempt in range(1, self.cfg.max_attempts + 1):
                self._attempt = attempt
                target = get_target()
                if target is None:
                    raise _Abort("object is no longer detected")
                try:
                    self._attempt_once(target, yaw)
                except _Retry as exc:
                    last_reason = str(exc)
                    if attempt < self.cfg.max_attempts:
                        self._note(f"attempt {attempt} failed ({last_reason}); retrying", logging.WARNING)
                    continue
                self._set(Phase.DONE)
                self._note(f"object {obj_id} placed successfully (attempt {attempt})")
                return CycleResult(obj_id, True, attempt, "placed", self._notes)
            raise _Abort(f"{last_reason} - giving up after {self.cfg.max_attempts} attempts")
        except _Abort as exc:
            self._safe_abort(str(exc))
            return CycleResult(obj_id, False, self._attempt, str(exc), self._notes)

    # ------------------------------------------------------------------ #
    def _attempt_once(self, target: Point, yaw: float) -> None:
        x, y, z = target
        above = (x, y, z + self.cfg.tcp_offset + self.cfg.approach_height)
        grasp = (x, y, z + self.cfg.tcp_offset)
        lifted = (x, y, z + self.cfg.tcp_offset + self.cfg.lift_height)
        px, py, pz = self.cfg.place_position
        place_above = (px, py, pz + self.cfg.tcp_offset + self.cfg.approach_height)
        place = (px, py, pz + self.cfg.tcp_offset)

        self._set(Phase.PRE_GRASP, target=above)
        self._move_or_abort(above, yaw)
        self._set(Phase.GRASP, target=grasp)
        self._move_or_abort(grasp, yaw)

        self._set(Phase.CLOSE)
        result = self.gripper.close(self.cfg.gripper_timeout_s)

        self._set(Phase.VERIFY_GRIP, grip=result.value)
        if result == GripResult.MISSED:
            self._note(f"MISSED GRASP on {self._obj_id}: GripperClosed=1 but PartGripped=0 "
                       f"- lift cancelled", logging.ERROR)
            self._recover(grasp, above, yaw)
            raise _Retry("missed grasp")
        if result != GripResult.GRIPPED:
            raise _Abort(f"gripper fault during close: {result.value}")

        # From here on we carry the part: every move is stopped if it is lost.
        self._set(Phase.LIFT, target=lifted)
        self._carry(lifted, yaw, "LIFT", above)
        self._set(Phase.PLACE, target=place)
        self._carry(place_above, yaw, "PLACE", place_above)
        self._carry(place, yaw, "PLACE", place_above)

        self._set(Phase.OPEN)
        if not self.gripper.open(self.cfg.gripper_timeout_s):
            raise _Abort("gripper did not open at the place position")
        self._set(Phase.RETREAT, target=place_above)
        self._move_or_abort(place_above, yaw)
        self._set(Phase.HOME)
        self._move_home_or_abort()

    def _carry(self, xyz: Point, yaw: float, step: str, clear_point: Point) -> None:
        """Move while holding the part; stop at once if PartGripped drops to 0."""
        lost = lambda: not self.gripper.part_gripped()  # noqa: E731
        result = self.arm.move_tool_to(xyz, yaw, abort_if=lost)
        if result != MoveResult.OK:
            self._raise_if_stopping()
        if result == MoveResult.FAILED:
            raise _Abort(f"motion failed during {step}")
        if result == MoveResult.INTERRUPTED or lost():
            self._note(f"PART LOST during {step} on {self._obj_id}: PartGripped=0 "
                       f"- motion stopped, not going to the drop location", logging.ERROR)
            self._recover(None, clear_point, yaw)
            raise _Retry(f"part lost during {step}")

    def _recover(self, here: Point | None, clear_point: Point, yaw: float) -> None:
        """Reopen the gripper where we are, then move up/clear for the next try."""
        self._set(Phase.RECOVER)
        if not self.gripper.open(self.cfg.gripper_timeout_s):
            raise _Abort("gripper did not reopen during recovery")
        self._move_or_abort(clear_point, yaw)

    # ------------------------------------------------------------------ #
    def _move_or_abort(self, xyz: Point, yaw: float) -> None:
        if self.should_stop():
            raise _Abort("shutdown requested")
        if self.arm.move_tool_to(xyz, yaw) != MoveResult.OK:
            self._raise_if_stopping()
            raise _Abort(f"motion to {tuple(round(v, 3) for v in xyz)} failed")

    def _move_home_or_abort(self) -> None:
        if self.should_stop():
            raise _Abort("shutdown requested")
        if self.arm.move_home() != MoveResult.OK:
            self._raise_if_stopping()
            raise _Abort("could not reach HOME")

    def _raise_if_stopping(self) -> None:
        """A motion cut short by Ctrl+C is a shutdown, not a motion fault."""
        if self.should_stop():
            raise _Abort("shutdown requested")

    def _safe_abort(self, reason: str) -> None:
        self._set(Phase.ABORTED, reason=reason)
        self._note(f"ABORT {self._obj_id}: {reason}", logging.ERROR)
        if self.should_stop():
            return                      # shutting down: do not start new motions
        # Never open above an unknown place while a part is held: keep it and go home.
        if not self.gripper.part_gripped():
            self.gripper.open(self.cfg.gripper_timeout_s)
        else:
            self._note("part still held - keeping gripper closed for safe removal", logging.WARNING)
        if self.arm.move_home() != MoveResult.OK:
            self._note("could not return HOME after abort - operator attention needed", logging.ERROR)

    def _set(self, phase: Phase, **info) -> None:
        self.phase = phase
        self.log.info(f"[{self._obj_id} | attempt {self._attempt}] -> {phase.value}")
        self.on_phase(phase, {"object": self._obj_id, "attempt": self._attempt, **info})

    def _note(self, text: str, level: int = logging.INFO) -> None:
        self._notes.append(text)
        self.log.log(level, text)
