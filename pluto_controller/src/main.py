#!/usr/bin/env python
'''basically this subscribes to topics published on by the inner and outer controller scripts
 and publishes those required values onto /drone_command'''

import rospy
import numpy as np

from geometry_msgs.msg import PoseArray
from plutodrone.msg import PlutoMsg
from pluto_controller.msg import ThrustMsg
from pluto_controller.msg import TorqueMsg

class Commander:
    '''Class that commands the drone with required thrust and torques.
    Uses the outer and inner loop controllers to find the desired control.
    '''

    # TODO: set up and subscribe to a topic for ref trajectory
    def __init__(self, des_pos=None):
        self._outer_controller_sub = rospy.Subscriber('/commander/thrust',
                                                      ThrustMsg,
                                                      self.thrust_callback)
        self._inner_controller_sub = rospy.Subscriber('/commander/torques',
                                                      TorqueMsg,
                                                      self.torque_callback)

        # TODO: setup subscribers and publishers, add proper args to above statements
        self.pluto_cmd = rospy.Publisher('/drone_command', PlutoMsg, queue_size=10)

        self._pos_sub = rospy.Subscriber('whycon/poses', PoseArray, self.get_pose)
        self.curr_pos = np.array([0, 0, 0], dtype=np.float64)

        self.cmd = PlutoMsg()
        self._req_thrust = 0
        self._req_torques = [0, 0, 0]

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

        self.des_pos = des_pos
        rospy.sleep(.1)

    def __clamp(self, x, lb, ub):
        '''Clamp values'''
        return max(min(x, ub), lb)

    def isThere(self):
        '''Function to check if drone is at desired position'''
        if (abs(self.des_pos - self.curr_pos) > 0.1).all():
            return True
        else:
            return False

    def control(self):
        '''Function to run the controller'''
        # Linear mapping lambdas
        thrust_map = lambda x: round(1000 * (1 + x/1.1172))
        torque_xy_map = lambda x: round(11049.72 * x + 1500)
        torque_z_map = lambda x: round(64516.13 * x + 1500)

        while not rospy.is_shutdown():
            self.cmd.rcRoll = torque_xy_map(self._req_torques[0])
            self.cmd.rcPitch = torque_xy_map(self._req_torques[1])
            self.cmd.rcYaw = torque_z_map(self._req_torques[2])
            self.cmd.rcThrottle = thrust_map(self._req_thrust)

            print("Applied Throttle =", self.cmd.rcThrottle)

            print('Reached =', self.isThere())
            print('Current Position =', self.curr_pos)

            #Publish the commanded values
            self.pluto_cmd.publish(self.cmd)
            rospy.sleep(.01)

    def thrust_callback(self, msg):
        '''Callback for the thrust'''
        self._req_thrust = msg.data.thrust_z

    def torque_callback(self, msg):
        '''Callback for the torque'''
        self._req_torques = [msg.data.torque_x,
                             msg.data.torque_y,
                             msg.data.torque_z]

    def arm(self):
        '''Function to arm the drone'''
        self.cmd.rcAUX4 = 1500
        self.cmd.rcThrottle = 1000
        self.pluto_cmd.publish(self.cmd)
        rospy.sleep(.1)

    def disarm(self):
        '''Function to diarm the drone'''
        self.cmd.rcAUX4 = 1100
        # self.cmd.rcThrottle = 1600
        self.pluto_cmd.publish(self.cmd)
        rospy.sleep(.1)

    def get_pose(self, msg):
        self.curr_pos[0] = msg.poses[0].position.x
        self.curr_pos[1] = msg.poses[0].position.y
        self.curr_pos[2] = msg.poses[0].position.z

def main():
    rospy.init_node('pluto_ude', anonymous=False)

    print("Initializing drone....")

    commander = Commander(des_pos=np.array([0, 0, 10], dtype=np.float64))
    commander.control()

    rospy.sleep(1)
    commander.disarm()
    rospy.sleep(1)

    print("Arming Drone.....")
    commander.arm()
    rospy.sleep(1)
    commander.control()
    
    print("\nDisarming drone.....")
    commander.disarm()
    rospy.sleep(1)
    print("Exiting....")


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
