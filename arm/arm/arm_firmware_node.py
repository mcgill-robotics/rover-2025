"""
Thank you for using TonyCode today. This script is what
will build the CAN frames for subsequent distribution on the CAN 
bus via the arm_hardware_node.

protocol.py is imported from the embedded repository.
This is to maintain the common meaning of IDs/data between
firmware and software.
"""

import rclpy
from rclpy.node import Node 
from std_msgs.msg import Float32MultiArray


class arm_firmware_node(Node):
    def __init__(self):
        
        super().__init__("arm_firmware_node")

        self.positionSubscriber = self.create

