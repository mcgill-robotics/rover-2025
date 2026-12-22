"""
Thank you for using TonyCode today. This script is what
will build the CAN frames for subsequent distribution on the CAN 
bus via the arm_hardware_node.

protocol.py is imported from the embedded repository.
This is to maintain the common meaning of IDs/data between
firmware and software.
"""

import math

import rclpy # ROS essentials
from rclpy.node import Node # We need this to have nodes
from std_msgs.msg import Float32MultiArray # This is the message type of arm_position_cmd

from msg_srv_interface.msg import CanFrame # Check this out in msg_srv_interface (not complicated)

# This is what we need from protocol.py
from rover_embedded.arm.esc_can.protocol import (
    MotorID, MotorType, RunSpec, build_single_run_frame,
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


class arm_firmware_node(Node):
    def __init__(self):

        super().__init__("arm_firmware_node")

        # Subscribe to arm position cmd 
        # + publish CAN frames to arm can cmd
        self.positionSubscriber = self.create_subscription(
            Float32MultiArray, "arm_position_cmd", self.on_position_cmd, 10)
        self.canPublisher = self.create_publisher(CanFrame, "arm_can_cmd", 10)

    # When a new command is published, build a set of singular run frames and throw them on the can command topic
    def on_position_cmd(self, msg: Float32MultiArray):
        for angle, (name, motor_id) in zip(msg.data, JOINTS):
            if math.isnan(angle):
                continue
            arb_id, payload = build_single_run_frame(
                motor_id, RunSpec.POSITION, math.degrees(angle), MotorType.STEERING)
            self.canPublisher.publish(CanFrame(id=arb_id, data=list(payload)))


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

