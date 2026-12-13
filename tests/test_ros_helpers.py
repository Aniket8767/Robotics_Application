"""run_node shutdown handling, tested with a stub rclpy (works with or without ROS installed)."""

import importlib
import sys
import types

import pytest


class RCLError(RuntimeError):
    """Same class name as rclpy's own error raised when the context is shut down."""


class FakeLogger:
    def __init__(self):
        self.lines = []

    def info(self, msg):
        self.lines.append(("info", msg))

    def fatal(self, msg):
        self.lines.append(("fatal", msg))


class FakeNode:
    def __init__(self):
        self.logger = FakeLogger()
        self.destroyed = False

    def get_logger(self):
        return self.logger

    def destroy_node(self):
        self.destroyed = True


@pytest.fixture
def helpers(monkeypatch):
    state = {"ok": True, "spin_error": None}
    rclpy = types.ModuleType("rclpy")
    executors = types.ModuleType("rclpy.executors")

    class ExternalShutdownException(Exception):
        pass

    executors.ExternalShutdownException = ExternalShutdownException

    def spin(node):
        state["ok"] = False  # SIGINT shut the context down while spinning
        raise state["spin_error"]

    rclpy.init = lambda args=None: None
    rclpy.spin = spin
    rclpy.ok = lambda: state["ok"]
    rclpy.try_shutdown = lambda: None
    rclpy.executors = executors
    rclpy.logging = types.SimpleNamespace(get_logger=lambda name: FakeLogger())
    monkeypatch.setitem(sys.modules, "rclpy", rclpy)
    monkeypatch.setitem(sys.modules, "rclpy.executors", executors)
    monkeypatch.delitem(sys.modules, "robotics_app.ros_helpers", raising=False)
    module = importlib.import_module("robotics_app.ros_helpers")
    yield module, state
    sys.modules.pop("robotics_app.ros_helpers", None)


def _run(module, node):
    with pytest.raises(SystemExit) as exit_info:
        module.run_node(lambda: node)
    return exit_info.value.code


def test_rcl_shutdown_error_after_sigint_exits_0_and_leaves_a_trace(helpers):
    module, state = helpers
    state["spin_error"] = RCLError("context is not valid")
    node = FakeNode()
    assert _run(module, node) == 0
    assert node.destroyed
    assert any(level == "info" and "spin ended during shutdown" in msg
               for level, msg in node.logger.lines), node.logger.lines


def test_real_bug_raised_during_shutdown_is_still_fatal(helpers):
    module, state = helpers
    state["spin_error"] = ValueError("bug in a callback")
    node = FakeNode()
    assert _run(module, node) == 1
    assert any(level == "fatal" and "ValueError" in msg
               for level, msg in node.logger.lines), node.logger.lines
