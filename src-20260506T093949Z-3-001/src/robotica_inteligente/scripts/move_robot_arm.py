#!/usr/bin/env python
#
# ROS node to move the UR5 arm robot to the goal position using MoveIt and
# open/close the gripper. It comunicates with the other nodes through the topic
# /ur5_goal, the student should add the appropiate topics for coordinate the tasks.
#
# Software License Agreement (BSD License)
#
# Copyright (c) 2013, SRI International
# All rights reserved.

from __future__ import print_function

import sys
import copy
import rospy
import moveit_commander
import moveit_msgs.msg
import geometry_msgs.msg
import std_msgs.msg
import tf
from tf.transformations import quaternion_from_euler

from math import pi, dist, cos, fabs
from moveit_commander.conversions import pose_to_list


# -------------------------------------------------------------------------
# BLOCK 1: Global configuration of the UR5 position and default joint states.
# ROBOT_POSITION is the UR5 base position in the global Gazebo/camera plane.
# The object is spawned around x=5.0, y=3.5 according to the practice file
# spawn_random_position.py, so this is used as the default reference.
# -------------------------------------------------------------------------

#TODO Define the global position of the robot.
ROBOT_POSITION = geometry_msgs.msg.Point(x=5.0, y=3.5, z=0.0)

#TODO Define joint positions of the arm (home position) and of the gripper (open and close)
# They muss be in radians.

# Safe home-like configuration for a UR5 arm. It places the arm in a repeatable
# configuration before Cartesian grasping.
HOME_JOINT_STATE = [
    0.0,
    -pi / 2.0,
    pi / 2.0,
    -pi / 2.0,
    -pi / 2.0,
    0.0
]

# The gripper has 9 joints and the positions muss be inside its limits.
# Open configuration: all finger joints relaxed/open.
OPEN_JOINT_STATE = [
    0.0, 0.0, 0.0,
    0.0, 0.0, 0.0,
    0.0, 0.0, 0.0
]

# Closed configuration: moderate closure value to grasp the red prism.
# The values are deliberately conservative to avoid exceeding typical joint limits.
CLOSE_JOINT_STATE = [
    0.75, 0.75, 0.75,
    0.75, 0.75, 0.75,
    0.75, 0.75, 0.75
]


# -------------------------------------------------------------------------
# BLOCK 2: Cartesian grasping parameters.
# These values define the approach height, grasp height, and lifting height.
# They may be adjusted slightly from RViz if the gripper stops too high/low.
# -------------------------------------------------------------------------

APPROACH_HEIGHT = 0.45
GRASP_HEIGHT = 0.20
LIFT_HEIGHT = 0.55

OBJECT_SCENE_HEIGHT = 0.10
OBJECT_BOX_SIZE = (0.10, 0.10, 0.20)

MAX_GRASP_PLANNING_ATTEMPTS = 3


class MoveUR5Node(object):

    def __init__(self):
        super(MoveUR5Node, self).__init__()

        ## Initialization of `moveit_commander`_ and the ROS node:
        moveit_commander.roscpp_initialize(sys.argv)
        rospy.init_node("move_UR5_node", anonymous=True)

        # -------------------------------------------------------------------------
        # BLOCK 3: Runtime parameters.
        # These parameters allow changing the UR5 global position without editing
        # the Python file, using rosrun private parameters.
        # -------------------------------------------------------------------------

        ROBOT_POSITION.x = rospy.get_param("~robot_global_x", ROBOT_POSITION.x)
        ROBOT_POSITION.y = rospy.get_param("~robot_global_y", ROBOT_POSITION.y)
        ROBOT_POSITION.z = rospy.get_param("~robot_global_z", ROBOT_POSITION.z)

        rospy.loginfo(
            "Using UR5 global position x=%.3f, y=%.3f, z=%.3f",
            ROBOT_POSITION.x,
            ROBOT_POSITION.y,
            ROBOT_POSITION.z
        )

        ## Initialize "RobotCommander". It gives information about the robot, such as its cinematic and the joint state.
        self.robot = moveit_commander.RobotCommander()

        ## Initizalize "PlanningSceneInterface". It offers a remote interface to get and set the scene where the robot works.
        self.scene = moveit_commander.PlanningSceneInterface(synchronous=True)

        ## Initialize "MoveGroupCommander". It is an interface for planning the position of a joint group.
        ## The robot UR5 has three groups:
        ## "arm": The joints of the robotic arm.
        ## "gripper": The joints of the gripper to open and close it.
        ## "gripper_mode": The gripper has differents modes, that allosw to move the fingers in other directions.
        ## This last group doesn't need to  be used in this assignment.
        self.move_arm = moveit_commander.MoveGroupCommander("arm")
        self.move_gripper = moveit_commander.MoveGroupCommander("gripper")

        # -------------------------------------------------------------------------
        # BLOCK 4: MoveIt planning configuration.
        # The planner is given more time and attempts to reduce random planning failures.
        # -------------------------------------------------------------------------

        self.move_arm.set_planning_time(10.0)
        self.move_arm.set_num_planning_attempts(10)
        self.move_arm.set_max_velocity_scaling_factor(0.25)
        self.move_arm.set_max_acceleration_scaling_factor(0.25)

        self.move_gripper.set_planning_time(5.0)
        self.move_gripper.set_num_planning_attempts(5)

        # Variables
        self.box_name = ""
        self.object_position = geometry_msgs.msg.Point()
        self.object_detected = False
        self.task_state = "WAIT_FOR_OBJECT"
        self.grasp_orientation = None

        # -------------------------------------------------------------------------
        # BLOCK 5: Scene reset and initial robot configuration.
        # The gripper opens first, then the arm moves to a known home configuration.
        # -------------------------------------------------------------------------

        #Remove all the objects in the scene, if there are.
        self.scene.remove_attached_object(self.move_arm.get_end_effector_link())
        self.scene.remove_world_object()
        rospy.sleep(1.0)

        #Go to home position
        self.go_to_joint_gripper_state(OPEN_JOINT_STATE)
        self.go_to_joint_arm_state(HOME_JOINT_STATE)

        # Save the current end-effector orientation after reaching HOME.
        # This orientation is reused for the vertical approach, as suggested in the statement.
        self.grasp_orientation = self.move_arm.get_current_pose().pose.orientation

        #TODO Consider additional subscribers and publishers for the communication between both robots.

        ## Publishers definition

        # Subscribers definition
        self.position_subscriber = rospy.Subscriber("/pose_array",
            geometry_msgs.msg.PoseArray, self.detection_callback, queue_size=1)

    def detection_callback(self, pose_array: geometry_msgs.msg.PoseArray):
        # Check if the object has been detected. It is communicated through the position in z.

        # -------------------------------------------------------------------------
        # BLOCK 6: Object detection callback.
        # The object position published by object_localization.py is converted from
        # global camera/world coordinates to the UR5 local MoveIt coordinates.
        # -------------------------------------------------------------------------

        if len(pose_array.poses) == 0:
            return

        object_global_position = pose_array.poses[0].position

        if object_global_position.z < 0:
            self.object_detected = False
            return

        self.object_position = self.convert_global_object_to_arm_frame(object_global_position)
        self.object_detected = True

    def convert_global_object_to_arm_frame(self, object_global_position: geometry_msgs.msg.Point):
        # -------------------------------------------------------------------------
        # BLOCK 7: Global-to-UR5 coordinate conversion.
        # The RGB-D camera estimates the object in the global plane. MoveIt receives
        # target coordinates with respect to the UR5 planning frame.
        # -------------------------------------------------------------------------

        object_arm_position = geometry_msgs.msg.Point()
        object_arm_position.x = object_global_position.x - ROBOT_POSITION.x
        object_arm_position.y = object_global_position.y - ROBOT_POSITION.y
        object_arm_position.z = OBJECT_SCENE_HEIGHT

        return object_arm_position

    def go_to_joint_arm_state(self, joint_goal):
        ## Movement to a joint position of the arm.
        ## The order of the joints is the following: shoulder_pan_joint, shoulder_lift_join,
        ## elbow_joint, wrist1_joint, wrist2_joint, wrist3:joint
        print("Target joint position of the robotic arm:")
        print(joint_goal)

        if len(joint_goal) != 6:
            print("Joint position not valid, UR5 has 6 joints.")
            return False

        # The command go() can be used with joint values, poses or without parameters,
        # if the target has been defined for the group.
        self.move_arm.go(joint_goal, wait=True)

        # The stop() function ensures that there isn't residual movement.
        self.move_arm.stop()

        # Check if the robot has reached the target.
        current_joints = self.move_arm.get_current_joint_values()
        return all_close(joint_goal, current_joints, 0.015)

    def go_to_joint_gripper_state(self, joint_goal):
        ## Movement to a joint position of the gripper.
        # The gripper has 9 joints, 3 for each finger.
        print("Target joint position of the gripper:")
        print(joint_goal)

        if len(joint_goal) != 9:
            print("Joint position not valid, the gripper has 9 joints.")
            return False

        # The command go() can be used with joint values, poses or without parameters,
        # if the target has been defined for the group.
        self.move_gripper.go(joint_goal, wait=True)

        # The stop() function ensures that there isn't residual movement.
        self.move_gripper.stop()

        # It isn't checked if the gripper reachs the target, because when it is closed
        # it will fail as it doesn't close completly when it graps the object, though
        # it achieves the task objective.
        return True

    def go_to_pose_arm_goal(self, pose_goal: geometry_msgs.msg.Pose):
        ## Movement to a cartesian pose, defined by the target position and orientation of the UR5 wrist.
        print("Target cartesian pose:")
        print(pose_goal)
        # We set the target pose and we use the command go() to plan and execute
        # the movement. The function returns if it has perform it.
        self.move_arm.set_pose_target(pose_goal)
        success = self.move_arm.go(wait=True)

       # The stop() function ensures that there isn't residual movement.
        self.move_arm.stop()

        # It is good to always clean the target pose.
        self.move_arm.clear_pose_targets()

        # Check if the robot has reached the target.
        current_pose = self.move_arm.get_current_pose().pose
        return success and all_close(pose_goal, current_pose, 0.1)

    def go_to_pose_with_retries(self, pose_goal: geometry_msgs.msg.Pose, description: str):
        # -------------------------------------------------------------------------
        # BLOCK 8: Robust Cartesian motion execution.
        # MoveIt can occasionally fail to plan even for reachable poses, so the same
        # target is attempted several times before declaring failure.
        # -------------------------------------------------------------------------

        for attempt_number in range(1, MAX_GRASP_PLANNING_ATTEMPTS + 1):
            rospy.loginfo(
                "Planning %s. Attempt %d/%d",
                description,
                attempt_number,
                MAX_GRASP_PLANNING_ATTEMPTS
            )

            if self.go_to_pose_arm_goal(pose_goal):
                rospy.loginfo("Motion succeeded: %s", description)
                return True

            rospy.logwarn("Motion failed: %s", description)
            rospy.sleep(0.5)

        return False

    def build_grasp_pose(self, x_position, y_position, z_position):
        # -------------------------------------------------------------------------
        # BLOCK 9: Cartesian pose construction for approach, grasp, and lift.
        # The position is changed while the saved HOME orientation is reused.
        # -------------------------------------------------------------------------

        target_pose = geometry_msgs.msg.Pose()
        target_pose.position.x = x_position
        target_pose.position.y = y_position
        target_pose.position.z = z_position

        if self.grasp_orientation is not None:
            target_pose.orientation = self.grasp_orientation
        else:
            target_pose.orientation = self.move_arm.get_current_pose().pose.orientation

        return target_pose

    def add_object(self, object_position: geometry_msgs.msg.Point):
        ## Add the object to the scene. The object position (x,y)
        ## should be respect the robot's base.
        print("Adding the object at the position x={}, y={}".format(object_position.x, object_position.y))
        object_pose = geometry_msgs.msg.PoseStamped()
        object_pose.header.frame_id = "world"
        object_pose.pose.position = copy.deepcopy(object_position)
        object_pose.pose.orientation.w = 1.0
        object_pose.pose.position.z = OBJECT_SCENE_HEIGHT
        self.box_name = "object"
        self.scene.add_box(self.box_name, object_pose, size=OBJECT_BOX_SIZE)
        rospy.sleep(0.5)

    def attach_object(self):
        ## Attach the object to the gripper. Manipulate objects requires that the robot be able to touch them
        ## while the planner doesn't consider the contact as a collision.
        touch_links = self.robot.get_link_names(group="gripper")
        self.scene.attach_box(self.move_arm.get_end_effector_link(), self.box_name, touch_links=touch_links)
        rospy.sleep(0.5)

    def detach_object(self):
        ## Detach the object.
        self.scene.remove_attached_object(self.move_arm.get_end_effector_link(), name=self.box_name)
        rospy.sleep(0.5)

    def remove_object(self):
        ## Remove the object, it should be detached previously.
        self.scene.remove_world_object(self.box_name)
        rospy.sleep(0.5)

    # TODO Define the functions to perform the task of grap the object and leave it in the mobile robot.
    # Consider the use of a state machine to coordinate the process.

    def execute_grasp_state_machine(self):
        # -------------------------------------------------------------------------
        # BLOCK 10: State machine for Part 1 object grasping.
        # The robot waits for a valid detection, adds the object to the MoveIt scene,
        # approaches from above, descends, closes the gripper, attaches the object,
        # and finally lifts it.
        # -------------------------------------------------------------------------

        if self.task_state == "WAIT_FOR_OBJECT":
            if not self.object_detected:
                rospy.loginfo_throttle(2.0, "Waiting for a valid red object detection on /pose_array...")
                return

            rospy.loginfo(
                "Detected object in UR5 frame: x=%.3f, y=%.3f, z=%.3f",
                self.object_position.x,
                self.object_position.y,
                self.object_position.z
            )

            self.task_state = "ADD_OBJECT_TO_SCENE"
            return

        if self.task_state == "ADD_OBJECT_TO_SCENE":
            self.add_object(self.object_position)
            self.task_state = "OPEN_GRIPPER"
            return

        if self.task_state == "OPEN_GRIPPER":
            self.go_to_joint_gripper_state(OPEN_JOINT_STATE)
            self.task_state = "APPROACH_OBJECT"
            return

        if self.task_state == "APPROACH_OBJECT":
            approach_pose = self.build_grasp_pose(
                self.object_position.x,
                self.object_position.y,
                APPROACH_HEIGHT
            )

            if self.go_to_pose_with_retries(approach_pose, "approach object from above"):
                self.task_state = "DESCEND_TO_OBJECT"
            else:
                rospy.logwarn("Could not reach approach pose. Returning to WAIT_FOR_OBJECT.")
                self.task_state = "WAIT_FOR_OBJECT"

            return

        if self.task_state == "DESCEND_TO_OBJECT":
            grasp_pose = self.build_grasp_pose(
                self.object_position.x,
                self.object_position.y,
                GRASP_HEIGHT
            )

            if self.go_to_pose_with_retries(grasp_pose, "descend to grasp height"):
                self.task_state = "CLOSE_GRIPPER"
            else:
                rospy.logwarn("Could not reach grasp pose. Returning to APPROACH_OBJECT.")
                self.task_state = "APPROACH_OBJECT"

            return

        if self.task_state == "CLOSE_GRIPPER":
            self.go_to_joint_gripper_state(CLOSE_JOINT_STATE)
            self.task_state = "ATTACH_OBJECT"
            return

        if self.task_state == "ATTACH_OBJECT":
            self.attach_object()
            self.task_state = "LIFT_OBJECT"
            return

        if self.task_state == "LIFT_OBJECT":
            lift_pose = self.build_grasp_pose(
                self.object_position.x,
                self.object_position.y,
                LIFT_HEIGHT
            )

            if self.go_to_pose_with_retries(lift_pose, "lift grasped object"):
                self.task_state = "FINISHED"
            else:
                rospy.logwarn("Could not lift the object. Keeping current state for safety.")

            return

        if self.task_state == "FINISHED":
            rospy.loginfo_throttle(5.0, "Part 1 completed: object grasped and lifted.")
            return

    def run(self):
        #Control loop
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            #TODO call the functions to perform the task.
            self.execute_grasp_state_machine()
            rate.sleep()


def all_close(goal, actual, tolerance):
    """
    A method to check if the values of both lists are inside a tolerance threshold.
    For a pose, the angle between both quaternions is also compared.
    @param: goal       A list of floats, a Pose or a PoseStamped or Point
    @param: actual     A list of floats, a Pose or a PoseStamped or Point
    @param: tolerance  A float
    @returns: bool
    """
    if type(goal) is list:
        for index in range(len(goal)):
            if abs(actual[index] - goal[index]) > tolerance:
                return False

    elif type(goal) is geometry_msgs.msg.PoseStamped:
        return all_close(goal.pose, actual.pose, tolerance)

    elif type(goal) is geometry_msgs.msg.Pose:
        x0, y0, z0, qx0, qy0, qz0, qw0 = pose_to_list(actual)
        x1, y1, z1, qx1, qy1, qz1, qw1 = pose_to_list(goal)
        # Euclidean distance
        d = dist((x1, y1, z1), (x0, y0, z0))
        # phi = angle between orientations
        cos_phi_half = fabs(qx0 * qx1 + qy0 * qy1 + qz0 * qz1 + qw0 * qw1)
        return d <= tolerance and cos_phi_half >= cos(tolerance / 2.0)

    elif type(goal) is geometry_msgs.msg.Point:
        x0, y0, z0 = actual.x, actual.y, actual.z
        x1, y1, z1 = goal.x, goal.y, goal.z
        # Euclidean distance
        d = dist((x1, y1, z1), (x0, y0, z0))
        return d <= tolerance

    return True


def main():
    try:
        print("Init move_UR5_node")
        node = MoveUR5Node()
        node.run()

    except rospy.ROSInterruptException:
        return
    except KeyboardInterrupt:
        return


if __name__ == "__main__":
    main()