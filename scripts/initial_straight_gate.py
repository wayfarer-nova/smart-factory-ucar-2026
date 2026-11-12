#!/usr/bin/env python
# -*- coding: utf-8 -*-

import math

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion


class InitialStraightGate(object):
    WAITING = 0
    STRAIGHT = 1
    STOPPING = 2
    RELAY = 3

    def __init__(self):
        self.distance = rospy.get_param("~straight_distance", 0.40)
        self.forward_speed = rospy.get_param("~forward_speed", 0.15)
        self.kp_yaw = rospy.get_param("~kp_yaw", 1.2)
        self.max_wz = rospy.get_param("~max_wz", 0.35)
        self.trigger_speed = rospy.get_param("~trigger_speed", 0.02)
        self.timeout = rospy.get_param("~timeout", 5.0)
        self.stop_duration = rospy.get_param("~stop_duration", 0.20)
        self.rate_hz = rospy.get_param("~rate", 30.0)

        self.state = self.WAITING
        self.odom = None
        self.last_nav_cmd = Twist()
        self.start_x = 0.0
        self.start_y = 0.0
        self.start_yaw = 0.0
        self.state_start = rospy.Time.now()

        self.cmd_pub = rospy.Publisher("cmd_vel_out", Twist, queue_size=1)
        rospy.Subscriber("cmd_vel_nav", Twist, self.nav_cb, queue_size=1)
        rospy.Subscriber("odom", Odometry, self.odom_cb, queue_size=1)

    def odom_cb(self, msg):
        self.odom = msg

    def nav_cb(self, msg):
        self.last_nav_cmd = msg
        if self.state == self.WAITING and self.odom is not None:
            speed = math.hypot(msg.linear.x, msg.linear.y)
            if speed > self.trigger_speed or abs(msg.angular.z) > self.trigger_speed:
                self.start_x, self.start_y, self.start_yaw = self.current_pose()
                self.state = self.STRAIGHT
                self.state_start = rospy.Time.now()
                rospy.loginfo("initial_straight_gate: start %.2fm straight assist", self.distance)

    def current_pose(self):
        p = self.odom.pose.pose.position
        q = self.odom.pose.pose.orientation
        yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
        return p.x, p.y, yaw

    @staticmethod
    def wrap_angle(angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    @staticmethod
    def clamp(value, low, high):
        return max(low, min(high, value))

    def run(self):
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            cmd = Twist()

            if self.state == self.WAITING:
                pass
            elif self.state == self.STRAIGHT:
                x, y, yaw = self.current_pose()
                traveled = math.hypot(x - self.start_x, y - self.start_y)
                elapsed = (rospy.Time.now() - self.state_start).to_sec()

                if traveled >= self.distance or elapsed >= self.timeout:
                    self.state = self.STOPPING
                    self.state_start = rospy.Time.now()
                    rospy.loginfo("initial_straight_gate: straight assist done, traveled %.3fm", traveled)
                else:
                    yaw_error = self.wrap_angle(self.start_yaw - yaw)
                    cmd.linear.x = self.forward_speed
                    cmd.linear.y = 0.0
                    cmd.angular.z = self.clamp(self.kp_yaw * yaw_error, -self.max_wz, self.max_wz)
            elif self.state == self.STOPPING:
                if (rospy.Time.now() - self.state_start).to_sec() >= self.stop_duration:
                    self.state = self.RELAY
                    rospy.loginfo("initial_straight_gate: relay move_base cmd_vel")
            else:
                cmd = self.last_nav_cmd

            self.cmd_pub.publish(cmd)
            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("initial_straight_gate")
    InitialStraightGate().run()
