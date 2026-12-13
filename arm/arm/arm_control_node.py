#!/usr/bin/env python3
import os # Needed for the fancy terminal joint list screen
import rclpy # Essential
import math
from rclpy.node import Node # Absolutely critical
from arm.arm_teleop import ArmTeleop # Importing our controller 
from msg_srv_interface.msg import GamePadInput # Need this one big time
# These ROS 2 message types are important
from std_msgs.msg import Float32MultiArray
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

# Enum for control schema
IK_CONTROL = 0
JOINT_CONTROL = 1

class arm_control_node(Node):
    def __init__(self):

        super().__init__("arm_control_node")

        # Buttons registering only on edge detection. CHANGE THIS if you want to alter the behaviour.
        self.edge_buttons = ["square_button", "triangle_button", "start_button", "o_button", "x_button",
                             "select_button", "home_button"]
        # Initializing the buttons' previous states to False.
        self.prev_buttons = {name: False for name in self.edge_buttons}
        # REALLY IMPORTANT LINE BELOW
        self.controller = ArmTeleop() 

        # I am unsure if the below value is correct
        self.deadzone = 0.1 

        self.cur_angles = [math.nan]*6 # Dummy values with blank instantiations
        self.current_schema = JOINT_CONTROL 
       
        # Subscribe to the gamepad input and the arm position feedback
        self.gamepadSubscriber = self.create_subscription(GamePadInput, "gamepad_input_arm", self.run, 10)
        self.feedbackSubscriber = self.create_subscription(Float32MultiArray, "arm_position_feedback", self.updateArmPosition, 10)

        # We'll be publishing to arm_position_cmd and the fault thingamajig
        self.position_publisher = self.create_publisher(Float32MultiArray, 'arm_position_cmd', 10)
        self.fault_publisher = self.create_publisher(Bool, "acknowledge_arm_faults", 10)

        # This script will be a client to the ROS calibration service.
        self.calibration_client = self.create_client(Trigger, "calibration_service")

    # This function be like: hey jimmy the joystick why are you in the range of -0.10 to 0.10?
    # jimmy the joystick: i don't know! I'm standing still!
    # function: well jimmy, that must be a mechanical thing making the reading never actually be zero.
    # I'll make sure that readings near zero are registered as such.
    # Jimmy the joystick: super thanks!!
    def not_in_deadzone_check(self, x_axis: float, y_axis: float) -> bool:
        return not ((-self.deadzone <= x_axis <= self.deadzone) and (-self.deadzone <= y_axis <= self.deadzone))
    
    # This calls the calibration service defined in the arm firmware node.
    def init_calibration(self):
        calibration_ready = self.calibration_client.service_is_ready()
        if calibration_ready:
            req = Trigger.Request()
            future = self.calibration_client.call_async(req)
            future.add_done_callback(self.on_calibration_response)
        else:
            self.get_logger().warning("The calibration service is not ready yet m'lord!")
        return

    # This is a callback to process the calibration service response
    def on_calibration_response(self, future):
        result = future.result()
        if result is None:
            self.get_logger().error("Scheisse! No calibration response!")
            return
        if result.success:
            self.get_logger().info(f"Calibration OK: {result.message}")
        else:
            self.get_logger().error(f"Calibration failed: {result.message}")
            
    def run(self, gamepad_input: GamePadInput):
        """
        Main control loop that processes gamepad input and updates arm angles accordingly
        """
        pressed = self.updatePressedButtons(gamepad_input)

        # Unsure if this causes both a calibration and a fault ACK 
        # because that would be a bit weird.
        if pressed["home_button"]:
            msg = Bool()
            msg.data = True
            self.fault_publisher.publish(msg)

            #Calibration
            self.init_calibration()
        else:
            msg = Bool()
            msg.data = False
            self.fault_publisher.publish(msg)

        # Creating a reference to the current angles to work off of.
        new_angles = self.cur_angles 

        #Check if there is input value for changing the speed
        if pressed["square_button"]:
            self.controller.speed_up()
        if pressed["o_button"]:
            self.controller.speed_down()
        
        #Check if there is input for cycling between joints/axes
        if pressed["triangle_button"]:
            self.controller.cycle_up()
        if pressed["x_button"]:
            self.controller.cycle_down()
        
        if pressed["select_button"]:
            self.controller.set_horizontal_lock(self.cur_angles)

        if self.current_schema == IK_CONTROL:
            #Check if there is input value for vertical plannar motion:
            if self.not_in_deadzone_check(gamepad_input.d_pad_y, 0):
                new_angles = self.controller.vertical_motion(gamepad_input.d_pad_y, self.cur_angles)

            #Check if there is input value for horizontal plannar motion:
            elif self.not_in_deadzone_check(gamepad_input.d_pad_x, 0):
                new_angles = self.controller.horizontal_motion(gamepad_input.d_pad_x, self.cur_angles)

            #Check if there is joystick value for depth plannar motion:
            elif self.not_in_deadzone_check(gamepad_input.l_stick_y, 0):
                new_angles = self.controller.depth_motion(gamepad_input.l_stick_y, self.cur_angles)

            #Check if there is input for up and down tilt
            elif gamepad_input.r2_button:
                new_angles = self.controller.upDownTilt(1, self.cur_angles)

            elif gamepad_input.l2_button:
                new_angles = self.controller.upDownTilt(-1, self.cur_angles)

        elif self.current_schema == JOINT_CONTROL:
            os.system("clear")
            print("Joint Control Activated")
            self.controller.print_joint_menu()
            #Check if there is joystick value for specific angle adjustment and if individual joint moment allowed
            if self.not_in_deadzone_check(gamepad_input.r_stick_y, 0):
                new_angles = self.controller.move_joint(gamepad_input.r_stick_y, self.cur_angles)


        #Check if there is input for enabling/disabling joint control
        if pressed["start_button"]: 
            os.system("clear")
            if self.current_schema == IK_CONTROL:
                self.current_schema = JOINT_CONTROL
                print("Joint Control Activated")
            else:
                self.current_schema = IK_CONTROL
                print("IK Mode Activated")

        msg = Float32MultiArray()
        msg.data = new_angles
        self.position_publisher.publish(msg)

    def updateArmPosition(self, position: Float32MultiArray) -> None:
        """
        Callback to update the current arm angles based on feedback from the arm firmware
        """
        self.cur_angles = position.data.tolist()

    def updatePressedButtons(self, gamepad_input: GamePadInput) -> dict:
        """
        Helper to determine which buttons are newly pressed 
        """
        pressed = {}
        for name in self.edge_buttons:
            now = bool(getattr(gamepad_input, name))
            pressed[name] = now and not self.prev_buttons[name]
            self.prev_buttons[name] = now
        return pressed
        
def main(args=None):
    rclpy.init(args=args)
    arm_control_ins = arm_control_node()
    rclpy.spin(arm_control_ins)

if __name__ == "__main__":
    main()
