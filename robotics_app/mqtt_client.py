"""Small wrapper around the paho-mqtt client.

Why a wrapper? Both MQTT users in this project (the gripper node and the
pick-and-place node) need the same things: connect with retries (the broker
may still be starting), re-subscribe after a reconnect, send JSON, route
incoming messages to handler functions, and shut down cleanly.

`InMemoryBroker` at the bottom offers the same publish/subscribe interface
without a network. It is used only by the unit tests.
"""

from __future__ import annotations

import json
import logging
import threading
import time
from typing import Any, Callable

Handler = Callable[[str, bytes], None]


def _topic_matches(pattern: str, topic: str) -> bool:
    """MQTT wildcard matching: '+' = one level, '#' = all remaining levels."""
    p_parts, t_parts = pattern.split("/"), topic.split("/")
    for i, p in enumerate(p_parts):
        if p == "#":
            return True
        if i >= len(t_parts) or (p != "+" and p != t_parts[i]):
            return False
    return len(p_parts) == len(t_parts)


def _encode(payload: Any) -> bytes:
    if isinstance(payload, bytes):
        return payload
    if isinstance(payload, str):
        return payload.encode()
    return json.dumps(payload).encode()


class MqttClient:
    """Thread-based paho client. Handlers run on paho's network thread."""

    def __init__(self, host: str, port: int, client_id: str,
                 logger: logging.Logger | None = None,
                 will: tuple[str, str] | None = None):
        import paho.mqtt.client as mqtt   # imported here so tests can run without paho

        self.host, self.port = host, port
        self.log = logger or logging.getLogger(client_id)
        self._handlers: list[tuple[str, Handler]] = []
        self._connected = threading.Event()
        self._client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id,
                                   clean_session=True)
        self._client.reconnect_delay_set(min_delay=1, max_delay=5)
        if will:
            self._client.will_set(will[0], will[1], qos=1, retain=True)
        self._client.on_connect = self._on_connect
        self._client.on_disconnect = self._on_disconnect
        self._client.on_message = self._on_message

    # --- lifecycle ----------------------------------------------------- #
    def connect(self, timeout_s: float = 30.0) -> None:
        """Connect, retrying until the broker answers or the timeout expires."""
        deadline = time.monotonic() + timeout_s
        while True:
            try:
                self._client.connect(self.host, self.port, keepalive=30)
                break
            except OSError as exc:
                if time.monotonic() > deadline:
                    raise ConnectionError(f"MQTT broker {self.host}:{self.port} unreachable: {exc}") from exc
                self.log.info(f"Waiting for MQTT broker {self.host}:{self.port} ({exc})")
                time.sleep(1.0)
        self._client.loop_start()
        if not self._connected.wait(max(1.0, deadline - time.monotonic())):
            self._client.loop_stop()
            raise ConnectionError(f"MQTT broker {self.host}:{self.port} did not accept the connection")

    def close(self) -> None:
        try:
            self._client.disconnect()
        finally:
            self._client.loop_stop()

    @property
    def connected(self) -> bool:
        return self._connected.is_set()

    # --- messaging ----------------------------------------------------- #
    def subscribe(self, topic_filter: str, handler: Handler) -> None:
        self._handlers.append((topic_filter, handler))
        if self.connected:
            self._client.subscribe(topic_filter, qos=1)

    def publish(self, topic: str, payload: Any, retain: bool = False) -> None:
        info = self._client.publish(topic, _encode(payload), qos=1, retain=retain)
        if info.rc != 0:
            self.log.warning(f"MQTT publish to {topic} failed (rc={info.rc})")

    # --- paho callbacks -------------------------------------------------- #
    def _on_connect(self, client, userdata, flags, reason_code, properties):
        if reason_code.is_failure:
            self.log.error(f"MQTT connection refused: {reason_code}")
            return
        self.log.info(f"Connected to MQTT broker {self.host}:{self.port}")
        for topic_filter, _ in self._handlers:     # re-subscribe after every (re)connect
            client.subscribe(topic_filter, qos=1)
        self._connected.set()

    def _on_disconnect(self, client, userdata, flags, reason_code, properties):
        self._connected.clear()
        if reason_code != 0:
            self.log.warning(f"MQTT disconnected ({reason_code}); paho will reconnect")

    def _on_message(self, client, userdata, msg):
        for topic_filter, handler in list(self._handlers):
            if _topic_matches(topic_filter, msg.topic):
                try:
                    handler(msg.topic, msg.payload)
                except Exception:
                    self.log.exception(f"Handler for {msg.topic} failed")


class InMemoryBroker:
    """Test double: same subscribe/publish API, delivers synchronously, keeps retained messages."""

    def __init__(self):
        self._handlers: list[tuple[str, Handler]] = []
        self.retained: dict[str, bytes] = {}
        self.log: list[tuple[str, Any]] = []
        self._lock = threading.RLock()

    def subscribe(self, topic_filter: str, handler: Handler) -> None:
        with self._lock:
            self._handlers.append((topic_filter, handler))
            for topic, payload in self.retained.items():
                if _topic_matches(topic_filter, topic):
                    handler(topic, payload)

    def publish(self, topic: str, payload: Any, retain: bool = False) -> None:
        data = _encode(payload)
        with self._lock:
            self.log.append((topic, json.loads(data) if data[:1] in (b"{", b"[") else data))
            if retain:
                self.retained[topic] = data
            handlers = [h for f, h in self._handlers if _topic_matches(f, topic)]
        for handler in handlers:
            handler(topic, data)

    def messages(self, topic: str) -> list[Any]:
        return [p for t, p in self.log if t == topic]
