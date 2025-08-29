#!/usr/bin/env python
import rospy
from pluto_utils import DroneFly
import numpy as np

def control_drone():
    print("Initializing drone....")
    drone = DroneFly(des_pos=np.array([0,0,20]))
    rospy.sleep(1)
    drone.disarm()
    rospy.sleep(1)
    print("Arming Drone.....")
    drone.arm()
    rospy.sleep(1)
    drone.position_hold()
    print("\nDisarming drone.....")
    drone.disarm()
    rospy.sleep(1)
    print("Exiting....")

if __name__ == '__main__':
    rospy.init_node('pluto_pid', anonymous=False)
    print("Starting.....")
    control_drone()
