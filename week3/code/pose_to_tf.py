#!/usr/bin/env python3
import math
import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from turtlesim.msg import Pose

class PoseToTfNode:
    def __init__(self):
        self.origin_ready = False
        self.x0 = 0.0
        self.y0 = 0.0
        self.broadcaster = tf2_ros.TransformBroadcaster()
        self.sub = rospy.Subscriber('/turtle1/pose', Pose, self.pose_callback)

    def pose_callback(self, msg):
        # 第一帧的 X、Y 作为平移原点
        if not self.origin_ready:
            self.x0 = msg.x
            self.y0 = msg.y
            self.origin_ready = True
            rospy.loginfo("原点已记录: x0=%.4f y0=%.4f", self.x0, self.y0)

        t = TransformStamped()
        t.header.stamp = rospy.Time.now()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'

        t.transform.translation.x = msg.x - self.x0
        t.transform.translation.y = msg.y - self.y0
        t.transform.translation.z = 0.0

        # 绕 Z 轴旋转，yaw = theta
        half = msg.theta / 2.0
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = math.sin(half)
        t.transform.rotation.w = math.cos(half)

        self.broadcaster.sendTransform(t)

if __name__ == '__main__':
    rospy.init_node('pose_to_tf')
    PoseToTfNode()
    rospy.spin()
