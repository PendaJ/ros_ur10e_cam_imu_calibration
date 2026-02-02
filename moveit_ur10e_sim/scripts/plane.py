#!/usr/bin/env python3

import sys
import rospy
import moveit_commander
import time
import os

def parse_txt_file(file_path):
    joint_positions = []
    with open(file_path, 'r') as file:
        for line in file:
            positions = line.strip().split(',')
            joint_positions.append([float(pos) for pos in positions])
    return joint_positions

def move_robot_to_positions(joint_positions, velocity_scaling=1.0, acceleration_scaling=1.0):  #0 is min and 1 is max
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node('move_group_python_interface', anonymous=True)

    robot = moveit_commander.RobotCommander()
    scene = moveit_commander.PlanningSceneInterface()
    #group = moveit_commander.MoveGroupCommander("manipulator") # For launching the real robot 
    group = moveit_commander.MoveGroupCommander("arm_group") # For launching the robot simulation

    group.set_planning_time(10)

    # Set the velocity and acceleration scaling factors
    group.set_max_velocity_scaling_factor(velocity_scaling)
    group.set_max_acceleration_scaling_factor(acceleration_scaling)

    for positions in joint_positions:
        group.go(positions, wait=True)
        group.stop()
        time.sleep(1)

    moveit_commander.roscpp_shutdown()

if __name__ == '__main__':
    # Use the correct path to the file
    file_path = os.path.expanduser('~/joints_config_plane.txt')  # Path to your uploaded file

    # Print the current working directory and the file path to debug
    print("Current working directory:", os.getcwd())
    print("File path:", file_path)

    joint_positions = parse_txt_file(file_path)
    #print(type(joint_positions))
    #print(joint_positions)
    move_robot_to_positions(joint_positions, velocity_scaling=1.0, acceleration_scaling=1.0)

