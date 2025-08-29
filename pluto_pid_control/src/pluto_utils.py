#!/usr/bin/env python

import rospy
from plutodrone.msg import PlutoMsg
from geometry_msgs.msg import PoseArray
from std_msgs.msg import Int32
from std_msgs.msg import Float32
from std_msgs.msg import Float64
import numpy as np

class DroneFly():
    """Class for controlling the PlutoX Quadrotor"""
    def __init__(self, des_pos=np.array([0,0,20])):
        self.pluto_cmd = rospy.Publisher('/drone_command', PlutoMsg, queue_size=10)

        rospy.Subscriber('whycon/poses', PoseArray, self.get_pose)
        # rospy.Subscriber('/drone_yaw', Float64, self.get_yaw)


        self.cmd = PlutoMsg()

        # position as x,y,z,yaw
        self.des_pos = np.array([0,0,20,0])
        self.curr_pos = np.array([0,0,0,0])

        self.prev_error = np.array([0,0,0,0])

        # kp and kd - pitch, roll, throttle, yaw
        self.kp = np.array([0,0,100,0])
        self.kd = np.array([0,0,10,0])

        # input as pitch, roll, throttle, yaw
        self.input = np.array([0,0,0,0])
        self.log = open('log.txt', 'w')

        self.cmd.rcRoll = 1500
        self.cmd.rcPitch = 1500
        self.cmd.rcYaw = 1500
        self.cmd.rcThrottle = 1500
        self.cmd.rcAUX1 = 1500
        self.cmd.rcAUX2 = 1500
        self.cmd.rcAUX3 = 1500
        self.cmd.rcAUX4 = 1000
        self.cmd.plutoIndex = 0

        self.i = 0
        rospy.sleep(.1)

    def isThere(self):
        if (abs(self.des_pos - self.curr_pos) > 0.1).all():
            return True
        else:
            return False

    def position_hold(self):
        while not rospy.is_shutdown():
            self.calcPID()
            self.cmd.rcRoll = self.input[1] + 1500
            self.cmd.rcPitch = self.input[0] + 1500
            self.cmd.rcYaw = self.input[3] + 1500
            self.cmd.rcThrottle = self.clamp(-self.input[2] + 1500, 1350, 2100)
            print("Applied Throttle =",self.cmd.rcThrottle)

            self.log.write("Throttle = ")
            self.log.write(str(self.cmd.rcThrottle))
            self.log.write("\t Current Position = ")
            self.log.write(str(self.curr_pos))
            self.log.write("\n")

            print('Reached =', self.isThere())
            print('Current Position =', self.curr_pos)

            #Publish the values
            self.pluto_cmd.publish(self.cmd)
            rospy.sleep(.01)


    def calcPID(self):
        err = self.des_pos - self.curr_pos
        self.input = self.kp*err + self.kd*(self.prev_error - err)
        self.prev_error = err

    def clamp(self, x, lb, ub):
        return max(min(x,ub),lb)

    def arm(self):
        self.cmd.rcAUX4 = 1500
        self.cmd.rcThrottle = 1000
        self.pluto_cmd.publish(self.cmd)
        rospy.sleep(.1)

    def disarm(self):
        self.cmd.rcAUX4 = 1100
        # self.cmd.rcThrottle = 1600
        self.pluto_cmd.publish(self.cmd)
        rospy.sleep(.1)

    def get_pose(self,pose):

        #This is the subscriber function to get the whycon poses
        #The x, y and z values are stored within the drone_x, drone_y and the drone_z variables

        x = pose.poses[0].position.x
        y = pose.poses[0].position.y
        z = pose.poses[0].position.z
        self.curr_pos = np.array([x,y,z,0])

    # def get_yaw(self,yaw):
    #
    #     #This is the subscriber function to get the whycon poses
    #     #The x, y and z values are stored within the drone_x, drone_y and the drone_z variables
    #
    #     self.currentyaw = yaw.data
