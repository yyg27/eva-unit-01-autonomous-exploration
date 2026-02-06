#!/usr/bin/env python3

import rospy
import math
import random
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

class Eva01_explorer:

    def __init__(self):
        rospy.init_node("eva_unit_01_explorer")

        rospy.loginfo("#"*50)
        rospy.loginfo("EVA-UNIT-01 INITIALIZING...")
        rospy.loginfo("NERV Autonomous Navigation System v1.0")
        rospy.loginfo("#"*50)

        self.cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=10)
        self.scan_sub = rospy.Subscriber("/scan", LaserScan, self.scan_cb)

        self.twist = Twist()
        self.scan = None

        #FSM states
        self.state = "FORWARD"
        self.state_timer = 0

        self.linear_speed = 0.12
        self.turn_speed = 0.8
        self.safe_distance = 0.50

        #prevent stuck
        self.stuck_counter = 0
        self.last_position = None
        self.last_avoid = None

        self.rate = rospy.Rate(10)

    def get_sector_min(self, i1, i2):
        scan = self.scan
        sector = scan.ranges[i1:i2]
        clean = [r for r in sector if not math.isinf(r) and not math.isnan(r)]
        return min(clean) if clean else float("inf")

    #callback
    def scan_cb(self, data):
        self.scan = data

    #FSM logic
    def update_state(self):
        n = len(self.scan.ranges)
        f1 = self.get_sector_min(0, int(0.06*n))
        f2 = self.get_sector_min(int(0.94*n), n)
        
        front = min(f1, f2)
        left  = self.get_sector_min(int(0.12*n), int(0.30*n))
        right = self.get_sector_min(int(0.70*n), int(0.88*n))

        if front < 0.35:
            self.state = "BACKUP"
            self.state_timer = 25
            rospy.loginfo(f"STUCK! - BACKUP")

        if self.state == "FORWARD":

            if front < self.safe_distance:
                if abs(left - right) < 0.15 and self.last_avoid is not None:
                    self.state = self.last_avoid
                else:
                    self.state = "AVOID_LEFT" if left > right else "AVOID_RIGHT"
                
                self.last_avoid = self.state    
                self.state_timer = 25
                rospy.loginfo(f"OBSTACLE --> {self.state}")

            elif random.random() < 0.005:
                self.state = "RANDOM_TURN"
                self.state_timer = 15
                rospy.loginfo("RANDOM EXPLORATION")

        elif self.state in ["AVOID_LEFT", "AVOID_RIGHT", "RANDOM_TURN", "BACKUP"]:
            self.state_timer -= 1
            if self.state_timer <= 0:
                self.state = "FORWARD"
                rospy.loginfo("BACK TO FORWARD")   

    #motion
    def apply_motion(self):
        self.twist.linear.x = 0.0
        self.twist.angular.z = 0.0

        if self.state == "FORWARD":
            self.twist.linear.x = self.linear_speed

        elif self.state == "AVOID_LEFT":
            self.twist.linear.x = 0.05
            self.twist.angular.z = self.turn_speed

        elif self.state == "AVOID_RIGHT":
            self.twist.linear.x = 0.05
            self.twist.angular.z = -self.turn_speed

        elif self.state == "RANDOM_TURN":
            self.twist.angular.z = random.choice([-1, 1]) * self.turn_speed

        elif self.state == "BACKUP":
            self.twist.linear.x = -0.15
            self.twist.angular.z = random.choice([-1,1]) * 0.6

        self.cmd_pub.publish(self.twist)

    #main loop
    def run(self):
        rospy.loginfo("EVA-01 MISSION STARTED")

        while not rospy.is_shutdown():
            if self.scan is None:
                self.rate.sleep()
                continue

            self.update_state()
            self.apply_motion()
            self.rate.sleep()

    def shutdown(self):
        rospy.loginfo("EVA UNIT–01 SHUTDOWN")
        self.cmd_pub.publish(Twist())

if __name__ == "__main__":
    try:
        eva = Eva01_explorer()
        rospy.on_shutdown(eva.shutdown)
        eva.run()
    except rospy.ROSInterruptException:
        pass

