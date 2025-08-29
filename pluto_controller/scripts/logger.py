#!/usr/bin/env python
'''Subscribes to the WhyCon position and logs it into a file'''

import rospy
from geometry_msgs.msg import PoseArray

LOG = open('log.txt', 'w')

def get_pose(pose):
    '''Callback for the position data'''
    x = pose.poses[0].position.x
    y = pose.poses[0].position.y
    z = pose.poses[0].position.z
    time = rospy.get_time()

    to_write = str(time) + ',' + str(x) + ',' + str(y) + ',' + str(z) + '\n'
    LOG.write(str(to_write))

rospy.init_node('logger', anonymous=True)
rospy.Subscriber('whycon/poses', PoseArray, get_pose)
