import math

import paho.mqtt.client as mqtt
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32MultiArray
from std_srvs.srv import Trigger

from rover_embedded.arm.esc_can.can_mqtt import (
    DEFAULT_MQTT_HOST, DEFAULT_MQTT_PORT, RX_TOPIC_FILTER,
)
from rover_embedded.arm.esc_can.protocol import MotorID, ReadSpec

from arm.arm_CANCommunication import ArmESCInterface

# Order used by arm_position_cmd, arm_position_feedback and arm_diagnostics.
# None = motor exists, but protocol.py has no CAN ID for it yet.
JOINTS = [
    ("waist",        MotorID.WAIST),
    ("shoulder",     MotorID.SHOULDER),
    ("elbow",        MotorID.ELBOW),
    ("pitch",        MotorID.PITCH),
    ("roll",         MotorID.ROLL),
    ("end_effector", MotorID.END_EFFECTOR),
]

PUBLISH_PERIOD_S = 0.1


class arm_firmware(Node):
    def __init__(self):
        super().__init__("arm_firmware_node")

        host = self.declare_parameter("mqtt_host", DEFAULT_MQTT_HOST).value
        port = self.declare_parameter("mqtt_port", DEFAULT_MQTT_PORT).value

        # Instantiate an MQTT client as well as an ArmESCInterface
        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
        self.client.on_connect = self.on_mqtt_connect
        self.arm_interface = ArmESCInterface(self.client)
        self.client.connect_async(host, port)
        self.client.loop_start()

        # Listen for commands on the below topics
        self.create_subscription(Float32MultiArray, "arm_position_cmd", self.on_position_cmd, 10)
        self.create_subscription(Bool, "acknowledge_arm_faults", self.on_ack_faults, 10)
        self.create_service(Trigger, "calibration_service", self.on_calibrate)

        # Establish publishing connections to the topics we'll push to
        self.position_pub = self.create_publisher(Float32MultiArray, "arm_position_feedback", 10)
        self.diagnostics_pub = self.create_publisher(Float32MultiArray, "arm_diagnostics", 10)
        self.create_timer(PUBLISH_PERIOD_S, self.publish_feedback)

    # MQTT SETUP (subscribing to the incoming arm data)

    def on_mqtt_connect(self, client, userdata, flags, reason_code, properties):
        if reason_code.is_failure:
            self.get_logger().warning(f"MQTT connect failed: {reason_code}")
            return
        client.subscribe(RX_TOPIC_FILTER)
        self.get_logger().info("Connected to MQTT broker")

    # ROS INTERRUPTS

    # Ok these are the interrupts that fire when
    # new things arrive on the topics that we follow.
    def on_position_cmd(self, msg: Float32MultiArray):
        if len(msg.data) < 6:
            self.get_logger().warning(f"arm_position_cmd too short: {len(msg.data)} values")
            return
        waist, shoulder, elbow, pitch, roll, end_effector = (math.degrees(a) for a in msg.data[:6])
        if any(math.isnan(v) for v in (waist, shoulder, elbow, pitch, roll, end_effector)):
            return
        self.arm_interface.broadcast_positions(waist, shoulder, elbow, pitch, roll, end_effector)

    # Note: We aren't using the run_position feature of the ArmESCInterface, because ideally we won't 
    # be controlling one joint at a time. That will likely be useful in testing though. 

    def on_ack_faults(self, msg: Bool):
        if not msg.data:
            return
        for _, motor_id in JOINTS:
            if motor_id is not None:
                self.arm_interface.acknowledge_faults(motor_id)

    def on_calibrate(self, request, response):
        for _, motor_id in JOINTS:
            if motor_id is not None:
                self.arm_interface.calibrate(motor_id)
        response.success = True
        response.message = "Calibration command sent"
        return response

    # Getting arm data back to the control scheme

    # Maybe you want to read one thing specifically! If so, this function is for you
    def read(self, motor_id, spec) -> float:
        if motor_id is None:
            return math.nan
        value = self.arm_interface.latest(motor_id, spec)
        return math.nan if value is None else value

    # This function kinda just sends all of the latest diagnostics to the position
    # and diagnostic topics. 
    def publish_feedback(self):
        positions = []
        diagnostics = []
        for _, motor_id in JOINTS:
            positions.append(math.radians(self.read(motor_id, ReadSpec.POSITION)))
            for spec in ReadSpec:
                diagnostics.append(self.read(motor_id, spec))

        self.position_pub.publish(Float32MultiArray(data=positions))
        self.diagnostics_pub.publish(Float32MultiArray(data=diagnostics))


# When you run this file it will launch the node (good!)
def main(args=None):
    rclpy.init(args=args)
    node = arm_firmware()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.client.disconnect()
        node.client.loop_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
