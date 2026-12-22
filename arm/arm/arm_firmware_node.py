"""
Thank you for using TonyCode today. This script is what
will build the CAN frames for subsequent distribution on the CAN 
bus via the arm_hardware_node.

protocol.py is imported from the embedded repository.
This is to maintain the common meaning of IDs/data between
firmware and software.

In terms of diagnostics, we also collect everything that the ESCs send 
and store it in a dictionary named latest. Then, every 0.1s, we 
yeet all the data in latest to the topic arm_diagnostics.

An upstream UI-affiliated node will be the one to record the
history of all this data and present it to the user all neat and such.
"""

import math
import time # This is needed to add timestamps to our incoming diagnostic messages

import rclpy # ROS essentials
from rclpy.node import Node # We need this to have nodes
from std_msgs.msg import Float32MultiArray # This is the message type of arm_position_cmd
from std_srvs.srv import Trigger # For the calibration service

from msg_srv_interface.msg import CanFrame # Check this out in msg_srv_interface (not complicated)

# This is what we need from protocol.py
from rover_embedded.arm.esc_can.protocol import (
    Action, MotorID, MotorType, ReadSpec, RunSpec, Sender,
    build_single_run_frame, decode_can_id, unpack_single_float,
)

# Collecting the MotorIDs from protocol.py
JOINTS = [
    ("waist",        MotorID.WAIST),
    ("shoulder",     MotorID.SHOULDER),
    ("elbow",        MotorID.ELBOW),
    ("pitch",        MotorID.PITCH),
    ("roll",         MotorID.ROLL),
    ("end_effector", MotorID.END_EFFECTOR),
]

PUBLISH_PERIOD = 0.1 # Changes how fast diagnostics are published. If anything, make it faster.
# (0.1s is a bit slow atm, idk should be fine)

MAX_AGE = 3.0 # Also kinda arbitrary

class arm_firmware_node(Node):
    def __init__(self):

        super().__init__("arm_firmware_node")

        # Subscribe to arm position cmd 
        # + publish CAN frames to arm can cmd
        self.positionSubscriber = self.create_subscription(
            Float32MultiArray, "arm_position_cmd", self.on_position_cmd, 10)
        self.canPublisher = self.create_publisher(CanFrame, "arm_can_cmd", 10)

        self.latest = {} # This is where we'll store our most recent values

        # Diagnostics publishers + the needed subscriber
        self.feedbackPublisher = self.create_publisher(
            Float32MultiArray, "arm_position_feedback", 10)
        self.diagnosticsPublisher = self.create_publisher(
            Float32MultiArray, "arm_diagnostics", 10)
        self.canSubscriber = self.create_subscription(
            CanFrame, "arm_can_feedback", self.on_can_feedback, 50)
        self.timer = self.create_timer(PUBLISH_PERIOD, self.publish_feedback)

        # Creating the calibration service
        self.calibrationService = self.create_service(
            Trigger, "calibration_service", self.on_calibrate)

    # When a new command is published, build a set of singular run frames and throw them on the can command topic
    def on_position_cmd(self, msg: Float32MultiArray):
        for angle, (name, motor_id) in zip(msg.data, JOINTS):
            if math.isnan(angle):
                continue
            arb_id, payload = build_single_run_frame(
                motor_id, RunSpec.POSITION, math.degrees(angle), MotorType.STEERING)
            self.canPublisher.publish(CanFrame(id=arb_id, data=list(payload)))

    # When the home button is pressed, tell each joint to calibrate.
    # This causes all joints to move at once which might be cringe!
    # If this is too harsh, tweaking will be needed. Right now, 
    # it's optimized for simplicity.
    def on_calibrate(self, request, response):
        for name, motor_id in JOINTS:
            arb_id, payload = build_single_run_frame(
                motor_id, RunSpec.CALIBRATION, 0.0, MotorType.STEERING)
            self.canPublisher.publish(CanFrame(id=arb_id, data=list(payload)))
        response.success = True
        response.message = "Calibration command sent to all joints"
        return response

    # Process an incoming diagnostic frame and update the dictionary named latest
    def on_can_feedback(self, msg: CanFrame):
        can_id = decode_can_id(msg.id)

        # Make sure it's a diagnostic frame
        if can_id.sender != Sender.SLAVE or can_id.action != Action.READ:
            return
        if len(msg.data) < 4:
            return

        # Unpack the data (only the second byte of current state contains the motor state, see the FW)
        data = bytes(msg.data)
        if can_id.spec == ReadSpec.CURRENT_STATE:
            value = float(data[1])
        else:
            value = unpack_single_float(data)

        # Update latest
        self.latest[(can_id.device_id, can_id.spec)] = (time.monotonic(), value)

    # Retrieve the latest value of whatever spec you're looking at
    def get_latest(self, motor_id, spec):
        if (motor_id, spec) not in self.latest:
            return math.nan
        stamp, value = self.latest[(motor_id, spec)]
        if time.monotonic() - stamp > MAX_AGE:
            return math.nan
        return value

    # (This is called every 0.1s by the timer created before)
    # Publish the current diagnostics collection
    def publish_feedback(self):
        positions = [math.radians(self.get_latest(motor_id, ReadSpec.POSITION))
                     for name, motor_id in JOINTS]
        self.feedbackPublisher.publish(Float32MultiArray(data=positions))

        diagnostics = [self.get_latest(motor_id, spec)
                       for name, motor_id in JOINTS for spec in ReadSpec]
        self.diagnosticsPublisher.publish(Float32MultiArray(data=diagnostics))


# When running the node, just kinda let it do its thing until we do ctrl + c
def main(args=None):
    rclpy.init(args=args)
    node = arm_firmware_node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

