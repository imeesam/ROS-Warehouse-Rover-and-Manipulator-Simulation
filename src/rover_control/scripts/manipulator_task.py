#!/usr/bin/env python3

import rospy
from sensor_msgs.msg import Range
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import Bool, Int32


class ManipulatorTask:

    def __init__(self):

        rospy.init_node("manipulator_task")

        self.pub = rospy.Publisher(
            "/arm_controller/command",
            JointTrajectory,
            queue_size=10
        )

        self.place_pub = rospy.Publisher(
            "/object_placed", Bool, queue_size=10
        )

        rospy.Subscriber("/manipulator/ultrasonic", Range, self.ultra_cb)
        rospy.Subscriber("/object_done", Int32, self.done_cb)

        self.distance       = float("inf")
        self.buffer         = []
        self.rover_returned = False

        self.last_log_time = rospy.Time.now()

        rospy.loginfo("=" * 50)
        rospy.loginfo("MANIPULATOR READY")
        rospy.loginfo("=" * 50)

    def ultra_cb(self, msg):
        self.distance = msg.range
        self.buffer.append(msg.range)
        if len(self.buffer) > 5:
            self.buffer.pop(0)

    def get_distance(self):
        if not self.buffer:
            return self.distance
        return sum(self.buffer) / len(self.buffer)

    def done_cb(self, msg):
        rospy.loginfo(f"Rover returned after cycle {msg.data}. Will touch again.")
        self.rover_returned = True

    def move(self, joints, duration=3.5):
        msg = JointTrajectory()
        msg.header.stamp = rospy.Time.now()
        msg.joint_names = [
            "shoulder_pitch_joint",
            "shoulder_roll_joint",
            "elbow_joint",
            "wrist_joint",
            "gripper_joint",
        ]
        point = JointTrajectoryPoint()
        point.positions = joints
        point.time_from_start = rospy.Duration(duration)
        msg.points.append(point)
        self.pub.publish(msg)

    def forward_bend(self):
        return [0.15, 0.0, 1.8, 1.2, 0.5]

    def release_pose(self):
        return [0.15, 0.0, 1.8, 1.2, 0.8]

    def home_pose(self):
        return [0.0, 0.0, 0.0, 0.0, 0.5]

    def touch(self):
        rospy.loginfo("ARM: Bending forward to touch rover")
        self.move(self.forward_bend(), 4.0)
        rospy.sleep(4.0)

        self.move(self.release_pose(), 2.5)
        rospy.sleep(2.5)

        rospy.loginfo("ARM: Sending start signal to rover")
        self.place_pub.publish(True)

        rospy.loginfo("ARM: Returning home")
        self.move(self.home_pose(), 2.8)
        rospy.sleep(2.8)

    def run(self):

        rate = rospy.Rate(10)

        # Phase 1: wait for rover to park next to arm
        rospy.loginfo("Waiting for rover to park next to arm ...")
        while not rospy.is_shutdown():
            dist = self.get_distance()
            now  = rospy.Time.now()
            if (now - self.last_log_time).to_sec() > 2.0:
                rospy.loginfo(f"Distance: {dist:.2f} m")
                self.last_log_time = now
            if dist < 0.85:
                rospy.loginfo(f"Rover detected at {dist:.2f} m — starting")
                rospy.sleep(1.0)
                break
            rate.sleep()

        # Phase 2: touch → wait for return → repeat
        while not rospy.is_shutdown():

            self.rover_returned = False
            self.touch()

            rospy.loginfo("Waiting for rover to complete path and return ...")
            while not rospy.is_shutdown() and not self.rover_returned:
                rate.sleep()

            rospy.loginfo("Rover is back. Next touch in 2 s ...")
            rospy.sleep(2.0)


if __name__ == "__main__":
    try:
        ManipulatorTask().run()
    except rospy.ROSInterruptException:
        rospy.loginfo("Manipulator node terminated.")
