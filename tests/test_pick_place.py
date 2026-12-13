"""Pick-and-place state machine with a fake arm and fake gripper."""

from robotics_app.gripper_client import GripResult
from robotics_app.pick_place_logic import (MoveResult, Phase, PickPlaceSequencer,
                                           SequenceConfig)

CFG = SequenceConfig(place_position=(0.15, 0.45, 0.05), tcp_offset=0.15,
                     approach_height=0.10, lift_height=0.20, max_attempts=2)
TARGET = (0.40, 0.20, 0.03)
PLACE_Z = CFG.place_position[2] + CFG.tcp_offset


class FakeGripper:
    def __init__(self, outcomes):
        self.outcomes = list(outcomes)
        self.holding = False
        self.calls = []

    def close(self, timeout_s=5.0):
        self.calls.append("close")
        result = self.outcomes.pop(0)
        self.holding = result == GripResult.GRIPPED
        return result

    def open(self, timeout_s=5.0):
        self.calls.append("open")
        self.holding = False
        return True

    def part_gripped(self):
        return self.holding


class FakeArm:
    def __init__(self, gripper, slip_on_move=None, fail_on_move=None):
        self.gripper = gripper
        self.moves = []
        self.slip_on_move = slip_on_move     # move number where the part slips
        self.fail_on_move = fail_on_move

    def move_home(self):
        self.moves.append("HOME")
        return MoveResult.OK

    def move_tool_to(self, xyz, yaw=0.0, abort_if=None):
        self.moves.append(tuple(round(v, 3) for v in xyz))
        if self.fail_on_move == len(self.moves):
            return MoveResult.FAILED
        if self.slip_on_move == len(self.moves):
            self.gripper.holding = False
        if abort_if and abort_if():
            return MoveResult.INTERRUPTED
        return MoveResult.OK


def run(outcomes, **arm_kw):
    gripper = FakeGripper(outcomes)
    arm = FakeArm(gripper, **arm_kw)
    phases = []
    seq = PickPlaceSequencer(arm, gripper, CFG, on_phase=lambda p, i: phases.append(p))
    result = seq.run("box", lambda: TARGET)
    return result, phases, arm, gripper


def went_to_place(arm):
    return any(m != "HOME" and abs(m[0] - 0.15) < 1e-6 and abs(m[1] - 0.45) < 1e-6 for m in arm.moves)


def test_complete_successful_cycle_order():
    result, phases, arm, gripper = run([GripResult.GRIPPED])
    assert result.success and result.attempts == 1
    order = [p for p in phases if p not in (Phase.RECOVER,)]
    assert order == [Phase.HOME, Phase.PRE_GRASP, Phase.GRASP, Phase.CLOSE, Phase.VERIFY_GRIP,
                     Phase.LIFT, Phase.PLACE, Phase.OPEN, Phase.RETREAT, Phase.HOME, Phase.DONE]
    assert (0.15, 0.45, round(PLACE_Z, 3)) in arm.moves
    assert gripper.calls == ["open", "close", "open"]


def test_missed_grasp_then_retry_succeeds():
    result, phases, arm, gripper = run([GripResult.MISSED, GripResult.GRIPPED])
    assert result.success and result.attempts == 2
    first_verify = phases.index(Phase.VERIFY_GRIP)
    assert phases[first_verify + 1] == Phase.RECOVER         # no LIFT after the miss
    assert gripper.calls == ["open", "close", "open", "close", "open"]
    assert any("MISSED GRASP" in line for line in result.log)


def test_missed_grasp_never_lifts_or_goes_to_place():
    result, phases, arm, gripper = run([GripResult.MISSED, GripResult.MISSED])
    assert not result.success
    assert Phase.LIFT not in phases and Phase.PLACE not in phases
    assert not went_to_place(arm)


def test_retry_failure_aborts_safely():
    result, phases, arm, gripper = run([GripResult.MISSED, GripResult.MISSED])
    assert result.attempts == 2 and "giving up after 2 attempts" in result.reason
    assert phases[-1] == Phase.ABORTED
    assert arm.moves[-1] == "HOME"                            # back to a safe pose
    assert gripper.calls[-1] == "open"                        # gripper left open (empty)


def test_part_lost_during_lift_stops_and_retries():
    # moves: 1 HOME, 2 above, 3 grasp, 4 lift (slip here)
    result, phases, arm, gripper = run([GripResult.GRIPPED, GripResult.GRIPPED], slip_on_move=4)
    assert result.success and result.attempts == 2
    assert any("PART LOST during LIFT" in line for line in result.log)
    # After the slip on the lift (move 4) the very next move is back above the object,
    # not towards the drop location.
    assert arm.moves[3] == (0.4, 0.2, 0.38)
    assert arm.moves[4] == (0.4, 0.2, 0.28)


def test_part_lost_during_transfer_to_place():
    # moves: 1 HOME, 2 above, 3 grasp, 4 lift, 5 place_above (slip here)
    result, phases, arm, gripper = run([GripResult.GRIPPED, GripResult.MISSED, GripResult.MISSED],
                                       slip_on_move=5)
    assert not result.success
    assert any("PART LOST during PLACE" in line for line in result.log)
    assert (0.15, 0.45, round(PLACE_Z, 3)) not in arm.moves   # never lowered at drop point


def test_gripper_timeout_aborts():
    result, phases, arm, gripper = run([GripResult.TIMEOUT])
    assert not result.success and "TIMEOUT" in result.reason
    assert phases[-1] == Phase.ABORTED


def test_motion_failure_aborts_and_goes_home():
    result, phases, arm, gripper = run([GripResult.GRIPPED], fail_on_move=2)
    assert not result.success and "failed" in result.reason
    assert arm.moves[-1] == "HOME"


def test_abort_while_holding_keeps_part():
    # fail the move down to the place position (move 6) while holding the part
    result, phases, arm, gripper = run([GripResult.GRIPPED], fail_on_move=6)
    assert not result.success
    assert gripper.calls[-1] == "close"                      # did not drop the part mid-air
    assert any("keeping gripper closed" in line for line in result.log)


def test_object_disappears_before_retry():
    gripper = FakeGripper([GripResult.MISSED])
    arm = FakeArm(gripper)
    targets = iter([TARGET, None])
    seq = PickPlaceSequencer(arm, gripper, CFG)
    result = seq.run("box", lambda: next(targets))
    assert not result.success and "no longer detected" in result.reason


def test_shutdown_request_stops_without_new_motion():
    gripper = FakeGripper([GripResult.GRIPPED])
    arm = FakeArm(gripper)
    seq = PickPlaceSequencer(arm, gripper, CFG, should_stop=lambda: True)
    result = seq.run("box", lambda: TARGET)
    assert not result.success and "shutdown" in result.reason
    assert arm.moves == []


def test_motion_stopped_by_shutdown_reports_shutdown_not_motion_failure():
    # Ur5eArm returns FAILED when stop_event is set mid-motion (Ctrl+C).
    stop = {"flag": False}
    gripper = FakeGripper([GripResult.GRIPPED])

    class StoppingArm(FakeArm):
        def move_tool_to(self, xyz, yaw=0.0, abort_if=None):
            stop["flag"] = True
            self.moves.append("stopped")
            return MoveResult.FAILED

    arm = StoppingArm(gripper)
    seq = PickPlaceSequencer(arm, gripper, CFG, should_stop=lambda: stop["flag"])
    result = seq.run("box", lambda: TARGET)
    assert not result.success
    assert result.reason == "shutdown requested"
    assert arm.moves == ["HOME", "stopped"]          # no motion started after the stop
