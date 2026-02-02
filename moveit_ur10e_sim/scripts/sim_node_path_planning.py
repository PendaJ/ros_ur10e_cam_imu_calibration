#! /usr/bin/python3

from __future__ import print_function
from six.moves import input
import sys
import numpy as np
import rospy
import moveit_commander
import moveit_msgs.msg
from geometry_msgs.msg import Pose, Point, Quaternion
import tf.transformations as tf
import actionlib


# Initialize the MoveIt commander and ROS node
moveit_commander.roscpp_initialize(sys.argv)
rospy.init_node('sim_node_path_planning', anonymous=True)

# Instantiate a RobotCommander object. This object is the outer-level interface to the robot.
robot = moveit_commander.RobotCommander()

# Instantiate a PlanningSceneInterface object. This object is an interface to the world surrounding the robot.
scene = moveit_commander.PlanningSceneInterface()

# Instantiate a MoveGroupCommander object. This object is an interface to one group of joints.
group_name = "arm_group"  # Replace "arm_group" with "manipulator" for the UR10
move_group = moveit_commander.MoveGroupCommander(group_name)

display_trajectory_publisher = rospy.Publisher('/move_group/display_planned_path', moveit_msgs.msg.DisplayTrajectory, queue_size=1)

exectute_trajectory_client = actionlib.SimpleActionClient('execute_trajectory', moveit_msgs.msg.ExecuteTrajectoryAction)

exectute_trajectory_client.wait_for_server()

planning_frame = move_group.get_planning_frame()

eef_link = move_group.get_end_effector_link()
#group_names = robot.get_group_names()



# Function to distribute points on a cylinder
def distribute_points_on_cylinder(radius, height, num_circles, num_points_per_circle, center):
    points = []
    for i in range(num_circles):  
        phi = 2 * np.pi * i / num_circles  # Angle for the circle
        for j in range(num_points_per_circle):
            theta = 2 * np.pi * j / num_points_per_circle  # Angle for the point around the circle
            x = center[0] + radius * np.cos(theta)  # x-coordinate
            y = center[1] + radius * np.sin(theta)  # y-coordinate
            z = center[2] + height * (i / num_circles)  # z-coordinate
            points.append((x, y, z))
    return np.array(points)/100

def distribute_points_on_plane(npx, npy, half_length, normal_vector, distance_from_origin,center):
    points = []
    A, B, C = normal_vector
    x_min, x_max = -half_length, half_length   # Make symmetrical distribution
    y_min, y_max = -half_length, half_length

    dx = (x_max - x_min) / (npx - 1) # distance between points to be added
    dy = (y_max - y_min) / (npy - 1)
    # Cover all cases from the explicit plane equation z = (-a*x - b*y +d)/ c
    if C == 0:
        if A == 0 and B == 0:
            raise ValueError("Normal vector cannot be zero.")

        # Plot the plane parallel to the (yz-plane global) but xz-plane in workspace of the robot 
        if A!= 0 and B==0:
            for i in range(npx):
                for j in range(npy):
                    z = x_min + i * dx
                    y = y_min + j * dy
                    x = np.full_like(z,distance_from_origin/A)
                    points.append((x + center[0], y + center[1], z + center[2]))

        # Plot the plane parallel to the xz-plane
        elif B!= 0 and  A==0:
            for i in range(npx):
                for j in range(npy):
                    x = x_min + i * dx
                    z = y_min + j * dy
                    y = np.full_like(z,distance_from_origin/B)
                    points.append((x + center[0], y + center[1], z + center[2]))

            yy = np.full_like(z,distance_from_origin/B)
        # Plot    
        elif A!=0 and B != 0:
            for i in range(npx):
                for j in range(npy):
                    z = x_min + i * dx
                    y = y_min + j * dy
                    x = (-B/A)*y - np.full_like(z, distance_from_origin/A)
                    points.append((x + center[0], y + center[1], z + center[2]))
                    
    else:
        # Fill the arrays using nested for-loops
        for i in range(npx):
            for j in range(npy):
                x = x_min + i * dx 
                y = y_min + j * dy
                z = (-A * x - B * y + distance_from_origin) / C
                points.append((x + center[0], y + center[1], z + center[2]))     
        
    return np.array(points)/100


# Function to align points to a special position
def align_points_to_position(points, special_pose):
    aligned_points = []
    for point in points:
        p = np.array(point) - np.array([special_pose.position.x, special_pose.position.y, special_pose.position.z])
        aligned_points.append(p)
    return aligned_points

# Function to calculate the rotation matrix aligning Z-axis
def z_aligned_rot_mat(target_position, reference_frame_position):
    direction = -np.array(target_position) + np.array(reference_frame_position)
    z_axis = direction / np.linalg.norm(direction)

    x_axis = np.array([1, 0, 0])
    if abs(np.dot(z_axis, x_axis)) > 0.9:
        x_axis = np.array([0, 1, 0])

    y_axis = np.cross(z_axis, x_axis)
    y_axis /= np.linalg.norm(y_axis)
    x_axis = np.cross(y_axis, z_axis)
    x_axis /= np.linalg.norm(x_axis)

    rotation_matrix = np.array([x_axis, y_axis, z_axis])
    rotation_matrix = rotation_matrix.T  # Transpose to match the conventional format
    return rotation_matrix

# Function to calculate the IK for each point and move the robot
def move_robot_to_points(points, reference_frame_position):
    for point in points:
        pose_goal = Pose()
        pose_goal.position.x = point[0]
        pose_goal.position.y = point[1]
        pose_goal.position.z = point[2]

        # Align the end-effector's orientation with the reference frame
        target_orientation_matrix = z_aligned_rot_mat(point, reference_frame_position)
        target_orientation_quat = tf.quaternion_from_matrix(
            np.vstack([np.hstack([target_orientation_matrix, [[0], [0], [0]]]), [0, 0, 0, 1]])
        )
        pose_goal.orientation = Quaternion(*target_orientation_quat)
        
        # Set the pose target for MoveIt!
   ##     move_group.set_pose_target(pose_goal)
        
        # Plan and execute the motion
    ##    success = move_group.go(wait=True)
    ##    move_group.stop()
        move_group.clear_pose_targets()

        success, plan, planning_time, error_code = move_group.plan()
        
        #Create a goal message object for the action server
        goal = moveit_msgs.msg.ExecuteTrajectoryGoal()
        #Update the trajectory in the goal message
        goal.trajectory = plan
        #Send the goal to the action server
        exectute_trajectory_client.send_goal(goal)
        exectute_trajectory_client.wait_for_result()
        
        if not success:
            rospy.logerr("Failed to move to the pose: {}".format(pose_goal))
        else:
            rospy.loginfo("Moved to pose: {}".format(pose_goal))
        
        rospy.sleep(1)

# Example parameters
special_pose = Pose()
special_pose.position.x = -1.0
special_pose.position.y = 0.0
special_pose.position.z = 1.0
special_pose.orientation.x = 0.0
special_pose.orientation.y = 0.0
special_pose.orientation.z = 0.0
special_pose.orientation.w = 1.0  # No rotation (identity quaternion)

radius = 10  # Radius of the cylinder
height = 0  # Height of the cylinder
num_circles = 1  # Number of circles around the cylinder
num_points_per_circle = 10  # Number of points per circle
center = [0.0, 0.0, 000.0]  # Center of the cylinder

npx, npy = 2, 5
normal_vector = [0, -0.2, 1]
distance_from_origin = 0
half_length_plane = 150

# Generate points on a cylinder
#points = distribute_points_on_cylinder(radius, height, num_circles, num_points_per_circle, center)
points = distribute_points_on_plane(npx, npy, half_length_plane, normal_vector, distance_from_origin, center)

move_group.set_goal_tolerance(0.511)  # Increase this value if necessary
joint_state = move_group.get_current_joint_values()
rospy.loginfo("Current Joint State: {}".format(joint_state))
move_group.set_max_velocity_scaling_factor(0.2)  # Set to a lower value if necessary
move_group.set_max_acceleration_scaling_factor(0.2)  # Set to a lower value if necessary


# Move the robot to each aligned point
move_robot_to_points(points, [special_pose.position.x, special_pose.position.y, special_pose.position.z])

# Shut down MoveIt cleanly
moveit_commander.roscpp_shutdown()
