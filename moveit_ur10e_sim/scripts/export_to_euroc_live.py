#!/usr/bin/env python3
import os
import csv
import yaml
import rospy
import cv2
from cv_bridge import CvBridge
from sensor_msgs.msg import Imu, Image

# -----------------------------
# Configure these
# -----------------------------
DATASET_ROOT = os.path.expanduser("~/ur10e_ws2/src/moveit_ur10e_sim/scripts/data/bags")  # path to rosbag file
CAM_TOPIC = "/camera_rgb/image_raw"
IMU_TOPIC = "/imu/data"

# If your camera is already rectified and has no distortion, you can set D=[0,0,0,0]
CAM_INTRINSICS = [500.0, 500.0, 320.0, 240.0]     # fx, fy, cx, cy  <-- PUT YOURS
CAM_DIST_COEFFS = [0.0, 0.0, 0.0, 0.0]            # k1,k2,p1,p2     <-- PUT YOURS

IMU_NOISE = {
    "accelerometer_noise_density": 0.02,
    "gyroscope_noise_density": 0.001,
    "accelerometer_random_walk": 0.0002,
    "gyroscope_random_walk": 0.00002,
}

# -----------------------------
bridge = CvBridge()

cam_dir = os.path.join(DATASET_ROOT, "mav0", "cam0")
imu_dir = os.path.join(DATASET_ROOT, "mav0", "imu0")
cam_data_dir = os.path.join(cam_dir, "data")

os.makedirs(cam_data_dir, exist_ok=True)
os.makedirs(imu_dir, exist_ok=True)

cam_csv_path = os.path.join(cam_dir, "data.csv")
imu_csv_path = os.path.join(imu_dir, "data.csv")

# Open CSVs once (append mode)
cam_csv_f = open(cam_csv_path, "w", newline="")
imu_csv_f = open(imu_csv_path, "w", newline="")
cam_writer = csv.writer(cam_csv_f)
imu_writer = csv.writer(imu_csv_f)

# EuRoC data.csv normally has a header. Your read_csv_rows likely skips comments,
# but to be safe, keep it minimal (NO header). If you want a header, prefix with '#'.
# cam_writer.writerow(["#timestamp [ns]", "filename"])
# imu_writer.writerow(["#timestamp [ns]", "w_x", "w_y", "w_z", "a_x", "a_y", "a_z"])

def stamp_to_ns(stamp):
    # ROS time -> integer nanoseconds
    return int(stamp.secs) * 1_000_000_000 + int(stamp.nsecs)

def cam_cb(msg: Image):
    t_ns = stamp_to_ns(msg.header.stamp)
    filename = f"{t_ns}.png"
    path = os.path.join(cam_data_dir, filename)

    # Convert and save
    cv_img = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
    ok = cv2.imwrite(path, cv_img)
    if not ok:
        rospy.logwarn(f"Failed to write image: {path}")
        return

    # Write CSV row: timestamp(ns), filename
    cam_writer.writerow([t_ns, filename])
    cam_csv_f.flush()

def imu_cb(msg: Imu):
    t_ns = stamp_to_ns(msg.header.stamp)

    wx = msg.angular_velocity.x
    wy = msg.angular_velocity.y
    wz = msg.angular_velocity.z

    ax = msg.linear_acceleration.x
    ay = msg.linear_acceleration.y
    az = msg.linear_acceleration.z

    # Your loader expects: timestamp(ns), w_x, w_y, w_z, a_x, a_y, a_z
    imu_writer.writerow([t_ns, wx, wy, wz, ax, ay, az])
    imu_csv_f.flush()

def write_yaml_files():
    cam_yaml = {
        "intrinsics": CAM_INTRINSICS,                 # [fx, fy, cx, cy]
        "distortion_coefficients": CAM_DIST_COEFFS,   # [k1,k2,p1,p2]
        # optional extras (won't hurt)
        "camera_model": "pinhole",
        "distortion_model": "radial-tangential",
    }
    with open(os.path.join(cam_dir, "sensor.yaml"), "w") as f:
        yaml.safe_dump(cam_yaml, f, sort_keys=False)

    imu_yaml = dict(IMU_NOISE)
    with open(os.path.join(imu_dir, "sensor.yaml"), "w") as f:
        yaml.safe_dump(imu_yaml, f, sort_keys=False)

def main():
    rospy.init_node("export_to_euroc", anonymous=True)

    write_yaml_files()

    rospy.Subscriber(CAM_TOPIC, Image, cam_cb, queue_size=10)
    rospy.Subscriber(IMU_TOPIC, Imu, imu_cb, queue_size=200)

    rospy.loginfo(f"Exporting EuRoC-like dataset to: {DATASET_ROOT}")
    rospy.loginfo("Ctrl+C to stop.")

    try:
        rospy.spin()
    finally:
        cam_csv_f.close()
        imu_csv_f.close()

if __name__ == "__main__":
    main()
