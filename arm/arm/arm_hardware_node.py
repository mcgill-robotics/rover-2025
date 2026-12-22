# The can library abstracts CAN stuff into awesome objects 
# like can.Bus and can.Message
import can
import rclpy
from rclpy.executors import ExternalShutdownException # The CANable might die like this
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

    def on_can_cmd(self, msg: CanFrame):
        try:
            # Send a CAN FD frame
            frame = can.Message(
                arbitration_id=msg.id,
                data=bytes(msg.data),
                is_extended_id=False,
                is_fd= 1,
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
        self.bus.shutdown()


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
