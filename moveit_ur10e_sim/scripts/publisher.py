#!/usr/bin/env python3

import rospy
from std_msgs.msg import String

def publisher():
    rospy.init_node('publisher', anonymous=True)  # Initialize the ROS node with the name 'publisher'
    pub = rospy.Publisher('chatter', String, queue_size=10)  # Create a publisher for the 'chatter' topic
    rate = rospy.Rate(1)  # Rate at which to publish messages (1 Hz)

    while not rospy.is_shutdown():  # Loop until the node is stopped
        message = "Hello, ROS!"  # Message to publish
        rospy.loginfo("Publishing: %s", message)
        pub.publish(message)  # Publish the message
        rate.sleep()  # Sleep according to the defined rate

if __name__ == '__main__':
    try:
        publisher()  # Start the publisher node
    except rospy.ROSInterruptException:
        pass
