"""
Welcome to TonyCode. This hardware node has a simple job.
It reads CanFrames (ROS messages) from arm_can_cmd, and publishes them on the CANbus.
Then, when it receives a diagnostic message (which will happen a lot, and very often)
it publishes a corresponding CanFrame on the topic arm_can_feedback.

If I'm not mistaken, the only node that this fella interacts with is the
arm_firmware_node.

If we want to change the hardware behaviour of how the CAN messages enter the bus,
this is the node you want to be editing. But if you want something else, like idk 
a quarter pounder with cheese, this is not the right place to be.
"""



# The can library abstracts CAN stuff into awesome objects 
# like can.Bus and can.Message
import can
import rclpy
from rclpy.executors import ExternalShutdownException # ROS might trigger this if it blows up
from rclpy.node import Node

# Our custom CAN frame message
from msg_srv_interface.msg import CanFrame

DEFAULT_CAN_CHANNEL = "/dev/ttyACM0" # To be changed to something not stupidly hard-coded
CAN_NOMINAL_BITRATE = 500_000
CAN_DATA_BITRATE = 2_000_000


class arm_hardware_node(Node):

    def __init__(self):

        super().__init__("arm_hardware_node")

        # Configuring what device we're talking to, defaults to ttyACM0
        channel = self.declare_parameter("can_channel", DEFAULT_CAN_CHANNEL).value

        # The CANable uses slcan firmware
        self.bus = can.Bus(interface="slcan", channel=channel)
        self.bus.set_bitrate(CAN_NOMINAL_BITRATE, CAN_DATA_BITRATE)
        self.get_logger().info(f"CANable open on {channel}")

        # Subscribing to commands
        self.canSubscriber = self.create_subscription(
            CanFrame, "arm_can_cmd", self.on_can_cmd, 10)

        # Publishing what it sees
        self.can_publisher = self.create_publisher(CanFrame, "arm_can_feedback", 10)

        # Activating the CAN rx callback 
        self.notifier = can.Notifier(self.bus, [self.on_can_rx])

    def on_can_cmd(self, msg: CanFrame):
        is_fd = len(msg.data) > 8
        try:
            # Send a CAN FD frame if applicable
            frame = can.Message(
                arbitration_id=msg.id,
                data=bytes(msg.data),
                is_extended_id=False,
                is_fd=is_fd,
                bitrate_switch=is_fd,
                check=True,
            )
        except ValueError as exc:
            # The 03X stuff below is just to interpret the three-character IDs correctly
            self.get_logger().warning(f"Dropping malformed frame 0x{msg.id:03X}: {exc}")
            return

        try:
            self.bus.send(frame)
        except can.CanError as exc:
            self.get_logger().error(f"Bus TX failed on 0x{msg.id:03X}: {exc}")

    def close(self):
        self.notifier.stop()
        self.bus.shutdown()

    def on_can_rx(self, frame: can.Message):
        # Report the data to the ROS topic
        msg = CanFrame(id=frame.arbitration_id, data=list(frame.data))
        self.can_publisher.publish(msg)
        
# Run until someone tells you not to
def main(args=None):
    rclpy.init(args=args)
    node = arm_hardware_node()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
