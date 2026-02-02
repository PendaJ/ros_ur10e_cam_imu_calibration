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

def move_robot_to_positions(joint_positions):
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node('move_group_python_interface', anonymous=True)

    robot = moveit_commander.RobotCommander()
    scene = moveit_commander.PlanningSceneInterface()
    group = moveit_commander.MoveGroupCommander("manipulator")

    group.set_planning_time(10)

    for positions in joint_positions:
        group.go(positions, wait=True)
        group.stop()
        time.sleep(1)

    moveit_commander.roscpp_shutdown()

if __name__ == '__main__':
    # Use the correct path to the file
    file_path = os.path.expanduser('~/joints_config_fibonnaci.txt')  # Path to your uploaded file

    # Print the current working directory and the file path to debug
    print("Current working directory:", os.getcwd())
    print("File path:", file_path)

    joint_positions = parse_txt_file(file_path)
    move_robot_to_positions(joint_positions)

