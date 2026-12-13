"""Small helpers shared by the three ROS 2 nodes."""

from __future__ import annotations

import logging
import sys
from typing import Callable

import rclpy
from rclpy.executors import ExternalShutdownException


class RosLogHandler(logging.Handler):
    """Send Python `logging` records (from the pure-Python modules) to the ROS logger."""

    def __init__(self, ros_logger):
        super().__init__()
        self.ros_logger = ros_logger

    def emit(self, record: logging.LogRecord) -> None:
        msg = self.format(record)
        if record.levelno >= logging.ERROR:
            self.ros_logger.error(msg)
        elif record.levelno >= logging.WARNING:
            self.ros_logger.warning(msg)
        else:
            self.ros_logger.info(msg)


def python_logger(node, name: str) -> logging.Logger:
    log = logging.getLogger(name)
    log.handlers[:] = [RosLogHandler(node.get_logger())]
    log.setLevel(logging.INFO)
    log.propagate = False
    return log


def run_node(factory: Callable[[], "rclpy.node.Node"]) -> None:
    """Standard main(): create node, spin, and always clean up on Ctrl+C."""
    rclpy.init(args=sys.argv)
    node = None
    exit_code = 0
    try:
        node = factory()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as exc:  # startup errors (bad IODD file, broker down, ...)
        if node is not None and not rclpy.ok():
            # SIGINT shut the context down while spin() was waiting: a normal shutdown.
            pass
        else:
            (node.get_logger() if node else rclpy.logging.get_logger("startup")).fatal(
                f"{type(exc).__name__}: {exc}")
            exit_code = 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(exit_code)
