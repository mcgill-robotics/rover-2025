"""
Welcome to TonyCode, we hope you enjoy your stay.

Essentially, this script has a couple jobs.

Class ArmESCInterface:
    Job 1. Read data from the arm RX topic and send it where it needs
    to go.
    Job 2. Act as an interface that the control scripts can use to send
    commands to the arm.

The actual instantiation of this interface will happen somewhere else.
Namely, the ROS firmware node.
Similarly to the can_mqtt.py structure, this choice makes testing
simpler.
"""

from __future__ import annotations

import logging
import threading

# ELEC PACKAGE IMPORTS
from rover_embedded.arm.esc_can.protocol import (
    Action, MotorID, MotorType, ReadSpec, RunSpec, Sender,
    build_multi_position_arm_frame, build_single_read_frame,
    build_single_run_frame, decode_can_id, unpack_single_float,
    ) # "Everything except the kitchen sink" ahhhh
from rover_embedded.arm.esc_can.can_mqtt import (
    tx_topic, rx_topic,
    topic_arb_id, RX_TOPIC_FILTER) # can_mqtt.py helper functions

import paho.mqtt.client

log = logging.getLogger(__name__)


class ArmESCInterface:
    def __init__(self, client: paho.mqtt.client.Client, *, qos: int = 0) -> None:
        self._client = client
        self._qos = qos

        self._lock = threading.Lock()
        self._latest: dict[tuple[int, int], float] = {}
        self._waiting: dict[tuple[int, int], threading.Event] = {}

        client.message_callback_add(RX_TOPIC_FILTER, self._on_rx)
        client.subscribe(RX_TOPIC_FILTER, qos=qos)

    def _send(self, arb_id: int, data: bytes) -> None:
        self._client.publish(tx_topic(arb_id), data.hex(), qos=self._qos)

    def run_position(self, joint: MotorID, pos: float) -> None:
        self._send(*build_single_run_frame(joint, RunSpec.POSITION, pos, MotorType.STEERING))

    def calibrate(self, joint: MotorID) -> None:
        self._send(*build_single_run_frame(joint, RunSpec.CALIBRATION, 0.0, MotorType.STEERING))

    def stop(self, joint: MotorID) -> None:
        self._send(*build_single_run_frame(joint, RunSpec.STOP, 0.0, MotorType.STEERING))

    def acknowledge_faults(self, joint: MotorID) -> None:
        self._send(*build_single_run_frame(joint, RunSpec.ACKNOWLEDGE_FAULTS, 0.0, MotorType.STEERING))

    def broadcast_positions(self, waist: float, shoulder: float, elbow: float) -> None:
        self._send(*build_multi_position_arm_frame({
            MotorID.WAIST: waist, MotorID.SHOULDER: shoulder, MotorID.ELBOW: elbow,
        }))

    def _on_rx(self, client, userdata, message) -> None:
        try:
            parsed = decode_can_id(topic_arb_id(message.topic))
            data = bytes.fromhex(message.payload.decode())
        except (UnicodeDecodeError, ValueError):
            log.warning("Dropping malformed RX on %s: %r", message.topic, message.payload)
            return

        if (parsed.sender != Sender.SLAVE or parsed.action != Action.READ
                or parsed.motor_type != MotorType.STEERING or len(data) < 4):
            return

        key = (parsed.device_id, parsed.spec)
        with self._lock:
            self._latest[key] = unpack_single_float(data)
            event = self._waiting.get(key)
        if event is not None:
            event.set()

    def _read(self, joint: MotorID, spec: ReadSpec,
              timeout: float = 0.5, retries: int = 3) -> float | None:
        key = (int(joint), int(spec))
        event = threading.Event()
        with self._lock:
            self._waiting[key] = event
        try:
            for attempt in range(retries):
                self._send(*build_single_read_frame(joint, spec, MotorType.STEERING))
                if event.wait(timeout):
                    with self._lock:
                        return self._latest[key]
                log.warning("Retry %d: no %s reply from %s", attempt + 1, spec.name, joint.name)
        finally:
            with self._lock:
                self._waiting.pop(key, None)
        log.error("No %s reply from %s", spec.name, joint.name)
        return None

    def read_position(self, joint: MotorID) -> float | None:
        return self._read(joint, ReadSpec.POSITION)

    def read_voltage(self, joint: MotorID) -> float | None:
        return self._read(joint, ReadSpec.VOLTAGE)

    def read_current(self, joint: MotorID) -> float | None:
        return self._read(joint, ReadSpec.CURRENT)

    def read_temperature(self, joint: MotorID) -> float | None:
        return self._read(joint, ReadSpec.TEMPERATURE)

    def ping(self, joint: MotorID) -> bool:
        return self._read(joint, ReadSpec.PING, retries=1) is not None
