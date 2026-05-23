#!/usr/bin/env python
"""Dummy observation publisher used for sim bringup / development."""
import cv_bridge
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image, JointState


bridge = cv_bridge.CvBridge()


def get_joint_states() -> JointState:
    msg = JointState()
    msg.header.stamp = rospy.Time.now()
    msg.name = [f"joint_{i}" for i in range(1, 8)]
    msg.position = np.zeros(7).tolist()
    return msg


def get_ee_pose() -> PoseStamped:
    msg = PoseStamped()
    msg.header.stamp = rospy.Time.now()
    msg.header.frame_id = "panda_link0"
    msg.pose.orientation.w = 1.0
    return msg


def get_image(frame_id: str) -> Image:
    img = np.zeros((480, 640, 3), dtype=np.uint8)
    msg = bridge.cv2_to_imgmsg(img, encoding="rgb8")
    msg.header.stamp = rospy.Time.now()
    msg.header.frame_id = frame_id
    return msg


def main() -> None:
    rospy.init_node("dummy_publisher")
    rate = rospy.Rate(100)

    external_pub = rospy.Publisher("/camera/color/image_raw", Image, queue_size=1)
    wrist_pub = rospy.Publisher("/wrist_camera/color/image_raw", Image, queue_size=1)
    joint_pub = rospy.Publisher("/joint_states", JointState, queue_size=1)
    ee_pub = rospy.Publisher(
        "/cartesian_impedance_example_controller/measured_pose",
        PoseStamped,
        queue_size=1,
    )

    while not rospy.is_shutdown():
        external_pub.publish(get_image("camera_link"))
        wrist_pub.publish(get_image("wrist_camera_link"))
        joint_pub.publish(get_joint_states())
        ee_pub.publish(get_ee_pose())
        rate.sleep()


if __name__ == "__main__":
    main()
