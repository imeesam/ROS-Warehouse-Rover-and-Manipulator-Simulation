#!/usr/bin/env python3

import rospy
import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import Bool, Int32


class RoverTask:

    def __init__(self):

        rospy.init_node("rover_task")

        self.cmd_pub = rospy.Publisher(
            "/rover/cmd_vel", Twist, queue_size=10
        )

        self.done_pub = rospy.Publisher(
            "/object_done", Int32, queue_size=10
        )

        rospy.Subscriber("/rover/odom",       Odometry, self.odom_cb)
        rospy.Subscriber("/rover/imu",        Imu,      self.imu_cb)
        rospy.Subscriber("/rover/ultrasonic", Range,    self.ultra_cb)
        rospy.Subscriber("/object_placed",    Bool,     self.obj_cb)

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.obs = 999
        self.object_ready = False
        
        self.start_x = None
        self.start_y = None

        self.state        = "WAIT"
        self.square_count = 0
        self.point_index  = 0
        self.waypoints    = []

        self.rate = rospy.Rate(40)
        rospy.loginfo("ROVER TASK STARTED")

    def odom_cb(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

    def imu_cb(self, msg):
        q = msg.orientation
        siny = 2 * (q.w * q.z + q.x * q.y)
        cosy = 1 - 2 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(siny, cosy)

    def ultra_cb(self, msg):
        self.obs = msg.range

    def obj_cb(self, msg):
        self.object_ready = msg.data

    def norm(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def stop(self):
        self.cmd_pub.publish(Twist())

    def move_to_point(self, gx, gy):
        dx = gx - self.x
        dy = gy - self.y
        dist = math.sqrt(dx * dx + dy * dy)
        target_yaw = math.atan2(dy, dx)
        yaw_error  = self.norm(target_yaw - self.yaw)

        cmd = Twist()

        if abs(yaw_error) > 0.45:
            cmd.linear.x  = 0.02
            cmd.angular.z = 2.2 if yaw_error > 0 else -2.2

        elif abs(yaw_error) > 0.12:
            cmd.linear.x  = 0.22
            cmd.angular.z = 2.0 * yaw_error

        else:
            if dist > 1.0:
                cmd.linear.x = 0.60
            elif dist > 0.4:
                cmd.linear.x = 0.38
            else:
                cmd.linear.x = 0.18
            cmd.angular.z = 0.8 * yaw_error

        if self.obs < 0.5:
            rospy.logwarn("OBSTACLE DETECTED")
            self.stop()
        else:
            self.cmd_pub.publish(cmd)

        return dist < 0.08

    def run(self):

        while not rospy.is_shutdown():

            if self.state == "WAIT":

                self.stop()

                if self.object_ready:
                    self.object_ready = False

                    if self.start_x is None:
                        self.start_x = self.x
                        self.start_y = self.y

                    self.waypoints = [
                        (self.start_x + 4.0, self.start_y),
                        (self.start_x + 4.0, self.start_y + 4.0),
                        (self.start_x,       self.start_y + 4.0),
                        (self.start_x,       self.start_y),
                    ]

                    self.point_index   = 0
                    self.square_count += 1
                    rospy.loginfo(f"STARTING SQUARE {self.square_count}")
                    self.state = "MOVE"

            elif self.state == "MOVE":

                gx, gy  = self.waypoints[self.point_index]
                reached = self.move_to_point(gx, gy)

                if reached:
                    self.stop()
                    rospy.sleep(0.15)
                    self.point_index += 1

                    if self.point_index >= 4:
                        rospy.loginfo(f"SQUARE {self.square_count} COMPLETE")
                        self.done_pub.publish(self.square_count)
                        self.state = "WAIT"

            self.rate.sleep()


if __name__ == "__main__":
    RoverTask().run()
