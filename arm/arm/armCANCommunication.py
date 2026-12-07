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
import time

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
    # The ESC interface takes an MQTT client in the
    # constructor. This decouples the interface from the
    # instantiation of the client, which is mucho bueno 
    # for testing.
    def __init__(self, client: paho.mqtt.client.Client, *, qos: int = 0) -> None:
        self._client = client
        self._qos = qos
        self._latest: dict[tuple[int, int], tuple[float, float]] = {}

        # Defining RX callbacks and subscribing to arm
        # info that is incoming.
        client.message_callback_add(RX_TOPIC_FILTER, self._on_rx)
        client.subscribe(RX_TOPIC_FILTER, qos=qos)

    # The helpers in protocol.py make sending commands straightforward

    def _send(self, arb_id: int, data: bytes) -> None:
        self._client.publish(tx_topic(arb_id), data.hex(), qos=self._qos)

    def run_position(self, joint: MotorID, pos: float) -> None:
        self._send(*build_single_run_frame(joint, RunSpec.POSITION, pos, MotorType.STEERING))

    # The calibration sequence is defined on the respective ESCs
    # Dieses Modul braucht keine Ahnung davon haben, was eigentlich passend ist. 
    def calibrate(self, joint: MotorID) -> None:
        self._send(*build_single_run_frame(joint, RunSpec.CALIBRATION, 0.0, MotorType.STEERING))

    def stop(self, joint: MotorID) -> None:
        self._send(*build_single_run_frame(joint, RunSpec.STOP, 0.0, MotorType.STEERING))

    def acknowledge_faults(self, joint: MotorID) -> None:
        self._send(*build_single_run_frame(joint, RunSpec.ACKNOWLEDGE_FAULTS, 0.0, MotorType.STEERING))

    def broadcast_positions(self, waist: float, shoulder: float, elbow: float, pitch: float, roll: float, end_effector: float) -> None:
        self._send(*build_multi_position_arm_frame({
            MotorID.WAIST: waist, MotorID.SHOULDER: shoulder, MotorID.ELBOW: elbow,
            MotorID.PITCH: pitch, MotorID.ROLL: roll, MotorID.END_EFFECTOR: end_effector
            }))

    # Hier brauchen wir mehr Erklaerung. Als neue Daten ankommen,
    # filtrieren wir die passende Werten. Danach bearbeiten wir
    # self._latest, einen Woerterbuch, der unser neuesten Daten anzeigt.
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

        # Adding a timestamp. Essentially, a data expiration timer (used in latest() below)
        # The dictionary "latest" itself stores data in a duo of tuples. [ (device ID, Spec), (data, time) ]
        self._latest[(parsed.device_id, parsed.spec)] = (unpack_single_float(data), time.monotonic())

    def request(self, joint: MotorID, spec: ReadSpec) -> None:
        self._send(*build_single_read_frame(joint, spec, MotorType.STEERING))

    def latest(self, joint: MotorID, spec: ReadSpec, max_age: float = 0.5) -> float | None:
        entry = self._latest.get((int(joint), int(spec)))
        if entry is None:
            return None
        value, received_at = entry
        if time.monotonic() - received_at > max_age:
            return None
        return value
