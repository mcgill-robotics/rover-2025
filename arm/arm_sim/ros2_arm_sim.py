#!/usr/bin/env python3

from std_msgs.msg import Float32MultiArray
from numpy import pi
import rclpy
from rclpy.node import Node
import numpy as np
import pybullet  as p
import pybullet_data
import sys
import os
import math
from ament_index_python.packages import get_package_share_directory  # CHANGED (new import): finds the installed URDF, see urdf_path

sys.path.append("..")

NUM_ROS_JOINTS = 6

TIMER_PERIOD = 0.1 # This is the period at which we do things and send commands                                
PHYSICS_STEP = 1.0 / 240.0 # It seems like PyBullet does 240 physics steps per second   
STEPS_PER_TICK = round(TIMER_PERIOD / PHYSICS_STEP)  # = 24


class Node_ArmSim (Node):

    def __init__(self):
        super().__init__('arm_sim')
        p.connect(p.GUI)

        p.setAdditionalSearchPath(pybullet_data.getDataPath()) # Adds the examples directory to the search path
        p.loadURDF("plane.urdf", [0, 0, -0.1]) # Loads a bigass plane floor

        urdf_path = os.path.join(get_package_share_directory("arm"), "model", "MR_arm.urdf") # Relies on the node being run after colcon build 
        # Before, the URDF was found in the source directory but this is not clean and does not work when using ros2 run [node] i.e. the normal way.
        self.robotId = p.loadURDF(urdf_path, [0, 0, 0], useFixedBase=1)

        # Bring the arm back to the origin + establish joint indices.
        p.resetBasePositionAndOrientation(self.robotId, [0, 0, 0], [0, 0, 0, 1])
        self.numJoints = p.getNumJoints(self.robotId)
        self.endEffectorIndex = self.numJoints - 1

        # Reset the joint positions.
        for i in range(self.numJoints):
            p.resetJointState(self.robotId, i, 0)

        # Set gravity and initialize the previous pose.
        # This is the thing we're going to draw the red trail from to show movement.
        p.setGravity(0, 0, -9.8)
        self.prevPose = [0, 0, 0]
        self.hasPrevPose = False 

        # Make the simulation only step forward when we tell it to (i.e. not running in the background).
        p.setRealTimeSimulation(0)
        p.setTimeStep(PHYSICS_STEP) # This is the default but keeping it specific is good.
        self.trailDuration = 5 # Aesthetics

        # Set everything to zero
        self.jointPoses = [0] * self.numJoints
        self.jointVels = [0] * self.numJoints
        self.jointTorq = [0] * self.numJoints
        self.desiredJointPos = [0] * self.numJoints

        # The subscription and publishing patterns correspond
        # exactly to the arm firmware node. I.E. this is a drop-in 
        # replacement.
        self.positionCmdSubscriber = self.create_subscription(
            Float32MultiArray,
            "arm_position_cmd",
            self.updateArmPosition,
            10
        )

        self.positionFbPublisher = self.create_publisher(
            Float32MultiArray,
            "arm_position_feedback",
            10
        )

        # This is us telling ROS to call the run function ten times per second.
        self.timer = self.create_timer(TIMER_PERIOD, self.run)

    # This function transfers a set of angles to the desiredJointPos array.
    # Also, it clamps the end effector to -pi, pi since this is the URDF file's 
    # limitation for the joint.
    def updateArmPosition(self, cmds: Float32MultiArray):
        for i, angle in enumerate(cmds.data[:NUM_ROS_JOINTS]):
            if math.isnan(angle):
                continue
            self.desiredJointPos[i] = angle

        self.desiredJointPos[5] = np.clip(self.desiredJointPos[5], -math.pi(), math.pi())
        self.desiredJointPos[6] = self.desiredJointPos[5]

        # To keep track of the desiredJointPos array, run this node in debug logging mode.
        self.get_logger().debug(f"Updated desiredJointPos: {self.desiredJointPos}")

    def run(self):

        # This one for loop is the real meat and potatoes of this whole simulation.
        # It applies our desired joint angles to the simulated motors and then
        # pybullet's speed controller handles the rest.
        for i in range(self.numJoints):
            p.setJointMotorControl2(
                bodyIndex=self.robotId,
                jointIndex=i,
                controlMode=p.POSITION_CONTROL,
                targetPosition=self.desiredJointPos[i],
                force=500,
                positionGain=0.03, # might need tuning
                velocityGain=1,
            )

        # The simulation runs faster than our control loop, so this makes things more realistic.
        # Also, it makes the simulation run faster which is cool.
        for _ in range(STEPS_PER_TICK):
            p.stepSimulation()

        # This is just for drawing the red trail to see how the arm tool is moving
        ls = p.getLinkState(self.robotId, self.endEffectorIndex)
        if self.hasPrevPose:
            p.addUserDebugLine(
                self.prevPose, ls[4], [1, 0, 0], 1, self.trailDuration
            )
        self.prevPose = ls[4]
        self.hasPrevPose = True 

        # Updating the actual joint states from the simulation
        # Everything should be in radians so I don't think conversion is needed.
        states = p.getJointStates(self.robotId, range(self.numJoints))
        for i in range(len(states)):
            self.jointPoses[i] = states[i][0] 
            self.jointVels[i] = states[i][1]
            self.jointTorq[i] = states[i][3]

        # Building a quick little message for the position feedback topic
        feedback_msg = Float32MultiArray()
        feedback_msg.data = [float(x) for x in self.jointPoses[:NUM_ROS_JOINTS]]
        self.positionFbPublisher.publish(feedback_msg)

def main(args=None):
    rclpy.init(args=args)
    driver = Node_ArmSim()
    try:
        rclpy.spin(driver)
    except KeyboardInterrupt:
        pass
    finally:
        driver.destroy_node()
        rclpy.shutdown()
        p.disconnect()

if __name__ == "__main__":
    main()
