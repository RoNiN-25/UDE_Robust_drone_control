#!/usr/bin/env python
'''Outer Loop Position Controller for Drone'''

import rospy
import numpy as np

from geometry_msgs.msg import PoseArray
from plutodrone.msg import PlutoSensorMsg
from pluto_controller.msg import AttitudeMsg
from pluto_controller.msg import ThrustMsg

from ude_base_controller import UDEBaseController
from integral import ForwardEuler
from params import DroneParams

class OuterLoopController:

    '''Class for Outer Loop Controller. Implements the UDEBaseController'''
    def __init__(self, rate=100):
        '''Constructor'''
        self._x_controller = UDEBaseController()
        self._y_controller = UDEBaseController()
        self._z_controller = UDEBaseController()

        self._f_virtual = np.array([0, 0, 0], dtype=np.float64)

        self._phi_des = 0
        self._theta_des = 0
        self._yaw_des = 0
        self._thrust = 0

        # Subscribe to the positional data from the whycon
        self._pose_sub = rospy.Subscriber('whycon/poses', PoseArray, self.__pose_callback)
        self._cur_pose = np.array([0, 0, 0], dtype=np.float64)

        # Subscribe to the sensor data which gives the accelerations
        self._acc_sub = rospy.Subscriber('/Pluto_sensor_data', PlutoSensorMsg, self.__acc_callback)
        # Initialize 3 integrators for velocities in x, y and z
        self._acc_integral = [ForwardEuler(IC=0, Ts=0.01)] * 3
        self._cur_vel = np.array([0, 0, 0], dtype=np.float64)

        # To use along with rospy.sleep() or other ways to control rate of publishing
        self._rate = rate

        # Static ref trajectory, can be changed by subscriber to another topic
        # TODO setup a topic for reference trajectory
        self._ref = np.array([0, 0, 10], dtype=np.float64)
        self._ref_dot = np.array([0, 0, 0], dtype=np.float64)


    def __initialize_x_controller(self, model_params, gains, init_states, tau):
        '''Function to initialize the x controller'''
        self._x_controller.set_states(init_states[0], init_states[1])
        self._x_controller.set_gains(gains[0], gains[1])
        self._x_controller.set_model_params(model_params[0], model_params[1], model_params[2])
        self._x_controller.set_tau(tau)
        # Hardcoded 0 as ua for x
        self._x_controller.set_const_ua(0)

    def __initialize_y_controller(self, model_params, gains, init_states, tau):
        '''Function to initialize the y controller'''
        self._y_controller.set_states(init_states[0], init_states[1])
        self._y_controller.set_gains(gains[0], gains[1])
        self._y_controller.set_model_params(model_params[0], model_params[1], model_params[2])
        self._y_controller.set_tau(tau)
        # Hardcoded 0 as ua for y
        self._y_controller.set_const_ua(0)

    def __initialize_z_controller(self, model_params, gains, init_states, tau):
        '''Function to initialize the z controller'''
        self._z_controller.set_states(init_states[0], init_states[1])
        self._z_controller.set_gains(gains[0], gains[1])
        self._z_controller.set_model_params(model_params[0], model_params[1], model_params[2])
        self._z_controller.set_tau(tau)
        # Hardcoded gravity as ua for z
        self._z_controller.set_const_ua(9.8)

    def __set_reference(self, ref, ref_dot):
        '''Function to update the reference values the base controllers
        are supposed to track
        '''
        self._x_controller.set_reference([ref[0], ref_dot[0]])
        self._y_controller.set_reference([ref[1], ref_dot[1]])
        self._z_controller.set_reference([ref[2], ref_dot[2]])

    def __clamp(self, x, lb, ub):
        '''Clamp the input'''
        return max(min(x, ub), lb)

    def __calculate_angles(self):
        '''Function to calculate the angles to be output'''
        self._f_virtual = np.array([self._x_controller.get_input(),
                                    self._y_controller.get_input(),
                                    self._z_controller.get_input()])

        Zb = self._f_virtual / np.linalg.norm(self._f_virtual)

        Xc = np.array([np.cos(self._yaw_des), np.sin(self._yaw_des), 0])
        Yb = np.cross(Zb, Xc) / np.linalg.norm(np.cross(Zb, Xc))
        Xb = np.cross(Yb, Zb)

        R = np.transpose(np.array([Xb, Yb, Zb]))

        cosine_phi = np.linalg.norm(R[[2, 2], [0, 2]])
        self._phi_des = np.arctan2(R[2, 1], cosine_phi)
        self._theta_des = np.arctan2(-R[2, 0], R[2, 2])

        self._phi_des = self.__clamp(self._phi_des, -np.pi/4, np.pi/4)
        self._theta_des = self.__clamp(self._theta_des, -np.pi/4, np.pi/4)
        self._thrust = self._f_virtual[2]

    def set_x_states(self, x_pos, x_vel):
        '''Set the states of the x axis UDE controller'''
        self._x_controller.set_states(x_pos, x_vel)

    def set_y_states(self, y_pos, y_vel):
        '''Set the states of the y axis UDE Controller'''
        self._y_controller.set_states(y_pos, y_vel)

    def set_z_states(self, z_pos, z_vel):
        '''Set the states of the z axis UDE Controller'''
        self._z_controller.set_states(z_pos, z_vel)

    def set_yaw_des(self, yaw_des):
        '''Set the desired yaw value'''
        self._yaw_des = yaw_des

    def get_phi_des(self):
        '''Get the value of phi'''
        return self._phi_des

    def get_theta_des(self):
        '''Get the value of theta'''
        return self._theta_des

    def get_psi_des(self):
        '''Get the desired value of psi'''
        return self._phi_des

    def get_thrust(self):
        '''Get the value of thrust'''
        return self._thrust

    def initialize_outer_loop_controller(self, model_params, gains, init_states, tau):
        '''Initialize the controllers'''
        self.__initialize_x_controller(model_params[0], gains[0], init_states[0], tau[0])
        self.__initialize_y_controller(model_params[1], gains[1], init_states[1], tau[1])
        self.__initialize_z_controller(model_params[2], gains[2], init_states[2], tau[2])

    def update_outer_loop_controller(self):
        '''Update the outer loop controller'''
        # TODO update the states before calling update_controller

        self.__set_reference(self._ref, self._ref_dot)
        self._x_controller.update_controller()
        self._y_controller.update_controller()
        self._z_controller.update_controller()

        self.__calculate_angles()

    def __pose_callback(self, msg):
        self._cur_pose = np.array([msg.poses[0].position.x,
                                   msg.poses[0].position.y,
                                   msg.poses[0].position.z])

    def __acc_callback(self, msg):
        self._cur_vel[0] = self._acc_integral[0](msg.accX)
        self._cur_vel[1] = self._acc_integral[1](msg.accY)
        self._cur_vel[2] = self._acc_integral[2](msg.accZ)


def main():
    """Compute the desired attitudes and commanded thrust
    and publish them to suitable topics.
    """
    des_att_pub = rospy.Publisher('/commander/desired_attitude', AttitudeMsg, queue_size=15)
    des_att_msg = AttitudeMsg()

    thrust_pub = rospy.Publisher('/commander/thrust', ThrustMsg, queue_size=15)
    thrust_msg = ThrustMsg()

    rospy.init_node('outer_loop_controller', anonymous=True)

    physical_params = DroneParams()
    model_params = [[0, 0, 1/physical_params.mass],
                    [0, 0, 1/physical_params.mass],
                    [0, 0, 1/physical_params.mass]]
    # str8 from sim
    gains = [[1.6, 1.3],
             [1.6, 1.3],
             [1.6, 1.3]]
    init_states = [[0, 0],
                   [0, 0],
                   [0, 0]]
    tau = [0.5,
           0.5,
           0.5]

    OLC = OuterLoopController()
    OLC.initialize_outer_loop_controller(model_params, gains, init_states, tau)

    # Run the outer controller at 100Hz
    rate = rospy.Rate(100)

    while not rospy.is_shutdown():
        OLC.update_outer_loop_controller()

        thrust_msg.thrust_z = OLC.get_thrust()

        des_att_msg.phi = OLC.get_phi_des()
        des_att_msg.theta = OLC.get_theta_des()
        des_att_msg.psi = OLC.get_psi_des()

        thrust_pub.publish(thrust_msg)
        des_att_pub.publish(des_att_msg)

        rate.sleep()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
