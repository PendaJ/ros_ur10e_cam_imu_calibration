# UR10e Multi-Sensor Calibration ROS Project

This repository contains:

- Hand-Multiple-Eyes calibration framework  
- Camera–IMU calibration  
- UR10e MoveIt integration  
- ROS bag recording tools  
- Chessboard-based extrinsic estimation

## Requirements
- ROS Noetic
- MoveIt
- OpenCV
- SciPy SLSQP solver

## Build

cd ~/ur10e_ws2
catkin_build



## Commands for testing and setup in Gazebo


roslaunch ur10e_robot ur10e_urdf.launch
roslaunch ur10e_robot ur10e_urdf_bright.launch


roslaunch moveit_setup_assistant setup_assistant.launch
roslaunch moveit_ur10e_sim demo_gazebo.launch 





## Regular Commands

roslaunch moveit_ur10e_sim full_ur10e_sim.launch

rosrun moveit_ur10e_sim node_set_predefined_pose.py 
or
rosrun moveit_ur10e_sim path_planning_node_hemisphere_cam_imu.py 
or
rosrun moveit_ur10e_sim path_planning_node_hemisphere_cam_imu_rosbag.py 

## Command for testing and setup

roslaunch ur10e_robot test.launch

## Check the sensor topics
rostopic list
rostopic echo /imu/data
rostopic echo /camera_rgb/image_raw

## View Camera Images
rosrun image_view image_view image:=/camera_rgb/image_raw


## Creating and exporting my EuroC dataset

A. Recording the data

cd ~/ur10e_ws2/src/moveit_ur10e_sim/scripts/my_euroc_dataset
rosbag record /imu/data /camera_rgb/image_raw

or give the bag file a specific name:

rosbag record -O run01.bag /imu/data /camera_rgb/image_raw


B. Playing back the rosbag for euroc exort

### Terminal 1:Start ROS core
roscore

### Terminal 2: Start the exporter (live mode) (Important: Start the exporter first so it doesn’t miss initial messages.)

cd ~/ur10e_ws2/src/moveit_ur10e_sim/scripts/data/bags/
python3 export_to_euroc_live.py
or
rosrun moveit_ur10e_sim export_to_euroc_live.py

### Terminal 3: Play the bag
rosbag play run01_20260129_153119.bag --clock
