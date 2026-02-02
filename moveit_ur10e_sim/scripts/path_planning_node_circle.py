#!/usr/bin/env python3

import sys
import rospy
import moveit_commander
from geometry_msgs.msg import PoseStamped
import random
import math
import actionlib
import moveit_msgs.msg

class MyRobot:
    def __init__(self, group_name):
        moveit_commander.roscpp_initialize(sys.argv)
        rospy.init_node('path_planning_node_circle', anonymous=True)

        self.robot = moveit_commander.RobotCommander()
        self.scene = moveit_commander.PlanningSceneInterface()
        self.group = moveit_commander.MoveGroupCommander(group_name)
        self.group.set_pose_reference_frame("base_link")

        #Create action client for the "Execute Trajectory" action server
        self.exectute_trajectory_client = actionlib.SimpleActionClient('execute_trajectory', moveit_msgs.msg.ExecuteTrajectoryAction)
        self.exectute_trajectory_client.wait_for_server()


        # Set maximum velocity scaling factor to double the maximum speed (2.0)
        self.group.set_max_velocity_scaling_factor(1.0)


        rospy.loginfo(f"Planning Group: {self.group.get_planning_frame()}")
        rospy.loginfo(f"End Effector Link: {self.group.get_end_effector_link()}")
        rospy.loginfo(f"Group Names: {self.robot.get_group_names()}")
        rospy.loginfo("MyRobot initialization completed.")

    def __del__(self):
        moveit_commander.roscpp_shutdown()
        rospy.loginfo("MyRobot object deleted.")



    def set_named_pose(self, arg_pose_name):
        rospy.loginfo('\033[32m' + "Going to Pose: {}".format(arg_pose_name) + '\033[0m')

        self.group.set_named_target(arg_pose_name)
        
        plan_success, plan, planning_time, error_code = self.group.plan()
        
        #Create a goal message object for the action server
        goal = moveit_msgs.msg.ExecuteTrajectoryGoal()

        #Update the trajectory in the goal message
        goal.trajectory = plan

        #Send the goal to the action server
        self.exectute_trajectory_client.send_goal(goal)
        self.exectute_trajectory_client.wait_for_result()

        #Print the current pose
        rospy.loginfo('\033[32m' + "Now at Pose: {}".format(arg_pose_name) + '\033[0m')


    def generate_pose(self, radius, center_x, center_y, center_z):
        target_poses = []
        for i in range(8):
            angle = i * (2 * math.pi / 8)  # Angle between each pose
            pose = PoseStamped()
            pose.header.frame_id = "base_link"
            pose.pose.position.x = center_x + radius * math.cos(angle)
            pose.pose.position.y = center_y + radius * math.sin(angle)
            pose.pose.position.z = center_z
            pose.pose.orientation.w = 1.0
            target_poses.append(pose)
        return target_poses

    def plan_joint_motion_to_pose(self, pose):
        rospy.loginfo("Going to new pose:")
        self.group.set_pose_target(pose)
        plan_success, joint_plan, _, _ = self.group.plan()
        if plan_success:
            # Set maximum velocity scaling factor for execution to double the maximum speed (2.0)
            self.group.set_max_velocity_scaling_factor(1.0)
            self.group.execute(joint_plan)
            rospy.loginfo("Joint motion to pose executed successfully.")
        else:
            rospy.logwarn("Failed to plan joint motion to pose.")

def main():
    arm = MyRobot("arm_group")
    # Generate target poses in a circular pattern
    target_poses = arm.generate_pose(radius=0.3, center_x= -0.7, center_y=0.0, center_z=0.6)

    # Move the robot to a presefined named pose
    arm.set_named_pose("home_pose") #Wait for 2 seconds
    rospy.sleep(1)

    for pose in target_poses:
        arm.plan_joint_motion_to_pose(pose)
    del arm

if __name__ == '__main__':
    main()
