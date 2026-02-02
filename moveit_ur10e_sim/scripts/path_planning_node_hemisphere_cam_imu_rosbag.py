#!/usr/bin/env python3
import sys
import os
import signal
import subprocess
import rospy
import moveit_commander
import actionlib
import moveit_msgs.msg
import numpy as np
from functools import partial
from datetime import datetime

# Import ROS image capturing related modules
from sensor_msgs.msg import Image
import cv2
from cv_bridge import CvBridge


def start_rosbag_record(bag_path: str, topics):
    """
    Start: rosbag record -O <bag_path> <topics...>
    Returns subprocess.Popen handle.
    """
    cmd = ["rosbag", "record", "-O", bag_path] + list(topics)

    # Start rosbag in its own process group so we can stop it cleanly (Ctrl-C style)
    proc = subprocess.Popen(
        cmd,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.STDOUT,
        preexec_fn=os.setsid  # Linux: create new process group
    )
    rospy.loginfo(f"Started rosbag recording: {bag_path}")
    return proc


def stop_rosbag_record(proc, timeout_sec: float = 10.0):
    """
    Stop rosbag by sending SIGINT (like Ctrl-C) so it finalizes the .bag properly.
    """
    if proc is None:
        return

    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)

        start_t = rospy.Time.now().to_sec()
        while proc.poll() is None and (rospy.Time.now().to_sec() - start_t) < timeout_sec:
            rospy.sleep(0.1)

        if proc.poll() is None:
            rospy.logwarn("rosbag did not stop in time; sending SIGKILL.")
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)

        rospy.loginfo("Stopped rosbag recording.")
    except Exception as e:
        rospy.logwarn(f"Failed to stop rosbag cleanly: {e}")


class MyRobot:
    def __init__(self, group_name: str):
        moveit_commander.roscpp_initialize(sys.argv)
        rospy.init_node('path_planning_node_hemisphere', anonymous=True)

        # Save captured images to a specified path
        self.dir_path = os.path.realpath(os.path.dirname(__file__))
        os.makedirs(os.path.join(self.dir_path, "data"), exist_ok=True)

        # Initialize CvBridge
        self.bridge = CvBridge()

        self.robot = moveit_commander.RobotCommander()
        self.scene = moveit_commander.PlanningSceneInterface()
        self.group = moveit_commander.MoveGroupCommander(group_name)
        self.group.set_pose_reference_frame("base_link_inertia")

        # Create action client for the "Execute Trajectory" action server
        self.exectute_trajectory_client = actionlib.SimpleActionClient(
            'execute_trajectory',
            moveit_msgs.msg.ExecuteTrajectoryAction
        )
        self.exectute_trajectory_client.wait_for_server()

        # --- SPEED SETTINGS (MoveIt request scaling) ---
        self.vel_scale = 1.0
        self.acc_scale = 1.0
        self.group.set_max_velocity_scaling_factor(self.vel_scale)
        self.group.set_max_acceleration_scaling_factor(self.acc_scale)

        rospy.loginfo(f"Planning Group: {self.group.get_planning_frame()}")
        rospy.loginfo(f"End Effector Link: {self.group.get_end_effector_link()}")
        rospy.loginfo(f"Group Names: {self.robot.get_group_names()}")
        rospy.loginfo("MyRobot initialization completed.")

    def __del__(self):
        try:
            moveit_commander.roscpp_shutdown()
        except Exception:
            pass
        rospy.loginfo("MyRobot object deleted.")

    def set_named_pose(self, arg_pose_name: str) -> bool:
        """Plan and execute a named target. Returns True on success."""
        rospy.loginfo('\033[32m' + f"Going to Pose: {arg_pose_name}" + '\033[0m')

        self.group.set_max_velocity_scaling_factor(self.vel_scale)
        self.group.set_max_acceleration_scaling_factor(self.acc_scale)

        self.group.set_named_target(arg_pose_name)

        plan_success, plan, planning_time, error_code = self.group.plan()

        # Guard: do not execute empty/failed plans
        if (not plan_success) or (plan is None) or (len(plan.joint_trajectory.points) == 0):
            rospy.logwarn(
                f"Planning failed for {arg_pose_name}. "
                f"success={plan_success}, planning_time={planning_time}"
            )
            self.group.clear_pose_targets()
            return False

        goal = moveit_msgs.msg.ExecuteTrajectoryGoal()
        goal.trajectory = plan

        self.exectute_trajectory_client.send_goal(goal)
        self.exectute_trajectory_client.wait_for_result()

        self.group.clear_pose_targets()

        rospy.loginfo('\033[32m' + f"Now at Pose: {arg_pose_name}" + '\033[0m')
        return True

    def get_end_effector_pose(self) -> np.ndarray:
        """Get the current end effector pose as a 4x4 homogeneous matrix."""
        current_pose = self.group.get_current_pose().pose

        position = np.array([
            current_pose.position.x,
            current_pose.position.y,
            current_pose.position.z
        ], dtype=float)

        orientation = np.array([
            current_pose.orientation.x,
            current_pose.orientation.y,
            current_pose.orientation.z,
            current_pose.orientation.w
        ], dtype=float)

        n = np.linalg.norm(orientation)
        if not np.isclose(n, 1.0) and n > 1e-12:
            orientation /= n

        a, b, c, d = orientation  # (x,y,z,w) as in your original code

        rotation_matrix = np.array([
            [1 - 2*(b**2 + c**2),        2*(a*b - c*d),        2*(a*c + b*d)],
            [2*(a*b + c*d),              1 - 2*(a**2 + c**2),  2*(b*c - a*d)],
            [2*(a*c - b*d),              2*(b*c + a*d),        1 - 2*(a**2 + b**2)]
        ], dtype=float)

        T = np.eye(4, dtype=float)
        T[:3, :3] = rotation_matrix
        T[:3, 3] = position
        return T

    def image_callback(self, image_msg, pose_index, image_folder, image_prefix):
        cv_image = self.bridge.imgmsg_to_cv2(image_msg, desired_encoding="bgr8")
        image_filename = os.path.join(image_folder, f"{image_prefix}_{pose_index}.png")
        cv2.imwrite(image_filename, cv_image)
        rospy.loginfo(f"Image captured and saved as {image_filename}")

        try:
            self.image_sub.unregister()
        except Exception:
            pass

    def capture_image(self, camera_topic, image_folder, image_prefix, pose_index):
        os.makedirs(image_folder, exist_ok=True)
        callback = partial(
            self.image_callback,
            pose_index=pose_index,
            image_folder=image_folder,
            image_prefix=image_prefix
        )
        self.image_sub = rospy.Subscriber(camera_topic, Image, callback)


def main():
    arm = MyRobot("arm_group")
    ee_poses = []

    # Move robot to home pose
    ok = arm.set_named_pose("home_pose")
    if not ok:
        rospy.logwarn("Failed to move to home_pose. Exiting.")
        return

    # Move robot to first target pose
    ok = arm.set_named_pose("target_pose_begin")
    if not ok:
        rospy.logwarn("Failed to move to target_pose_begin. Exiting.")
        return

    # Small delay (does not affect speed; just lets things settle)
    rospy.sleep(1) # in seconds

    num_poses = 120

    # -----------------------------
    # START ROSBAG RECORDING HERE (just before target_pose_0)
    # -----------------------------
    bag_dir = os.path.join(arm.dir_path, "data", "bags")
    os.makedirs(bag_dir, exist_ok=True)

    # If you literally want "run01.bag" every time, use this:
    # bag_path = os.path.join(bag_dir, "run01.bag")
    # If you'd rather avoid overwriting, use timestamped name:
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    bag_path = os.path.join(bag_dir, f"run01_{stamp}.bag")

    topics = ["/imu/data", "/camera_rgb/image_raw"]
    bag_proc = None

    try:
        bag_proc = start_rosbag_record(bag_path, topics)
        #rospy.sleep(0.3)  # let rosbag subscribe before motion starts

        # -----------------------------
        # Pose loop (target_pose_0 ... target_pose_{num_poses-1})
        # -----------------------------
        for i in range(num_poses):
            pose_name = f"target_pose_{i}"

            ok = arm.set_named_pose(pose_name)
            if not ok:
                rospy.logwarn(f"Skipping pose {pose_name} due to planning/execution failure.")
                continue

            ee_poses.append(arm.get_end_effector_pose())

    finally:
        # -----------------------------
        # STOP ROSBAG RECORDING HERE (after last target pose)
        # -----------------------------
        stop_rosbag_record(bag_proc)

    rospy.loginfo("Pose loop completed!")

    # Print poses
    for i, pose in enumerate(ee_poses):
        print(f"End effector pose for target_pose_{i}:")
        print(pose)

    # Save poses
    ee_txt = os.path.join(arm.dir_path, "data", "ee_poses.txt")
    with open(ee_txt, 'w') as file_ee:
        for item in ee_poses:
            file_ee.write(str(item) + '\n')

    ee_npy = os.path.join(arm.dir_path, "data", "ee_poses.npy")
    np.save(ee_npy, ee_poses)

    rospy.loginfo("End-Effector poses all saved!")


if __name__ == '__main__':
    main()
