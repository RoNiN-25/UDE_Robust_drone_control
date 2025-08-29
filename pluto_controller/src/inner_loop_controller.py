#!/usr/bin/env python
'''Inner loop attitude controller using UDE'''

import rospy
import numpy as np

from geometry_msgs.msg import PoseArray
from plutodrone.msg import PlutoSensorMsg
from pluto_controller.msg import AttitudeMsg
from pluto_controller.msg import TorqueMsg

from ude_base_controller import UDEBaseController
from params import DroneParams

class InnerLoopController():
    def __init__(self, params, rate=1000):
        self._rate = rate
        self._phi_controller = UDEBaseController()
        self._theta_controller = UDEBaseController()
        self._psi_controller = UDEBaseController()

        self._torques = np.zeros((3, 1))
        self._I = np.array(params.moments_of_inertia)

        self._MAX_TORQUE_XY = params.MAX_TORQUE_XY
        self._MAX_TORQUE_Z = params.MAX_TORQUE_Z

        # Subscriber for raw sensor IMU data
        self._att_sub = rospy.Subscriber('/Pluto_sensor_data',
                                         PlutoSensorMsg,
                                         self.__sensor_callback)
        self._cur_angles = np.array([0, 0, 0], dtype=np.float64)
        self._cur_omega = np.array([0, 0, 0], dtype=np.float64)

        # Subscriber for desired attitude
        self._desired_att_sub = rospy.Subscriber('/commander/desired_attitude',
                                                 AttitudeMsg,
                                                 self.__desired_att_callback)
        self._ref_att = np.array([0, 0, 0], dtype=np.float64)


    def __clamp(self, x, lb, ub):
        return max(min(x, ub), lb)

    def __initialize_phi_controller(self, gains, init_states, tau):
        '''Function to initialize the phi controller'''
        self._phi_controller.set_states(init_states[0], init_states[1])
        self._phi_controller.set_gains(gains[0], gains[1])
        self._phi_controller.set_tau(tau)

    def __initialize_theta_controller(self, gains, init_states, tau):
        '''Function to initialize the theta controller'''
        self._theta_controller.set_states(init_states[0], init_states[1])
        self._theta_controller.set_gains(gains[0], gains[1])
        self._theta_controller.set_tau(tau)

    def __initialize_psi_controller(self, gains, init_states, tau):
        '''Function to initialize the psi controller'''
        self._psi_controller.set_states(init_states[0], init_states[1])
        self._psi_controller.set_gains(gains[0], gains[1])
        self._psi_controller.set_tau(tau)

    def __calculate_torques(self):
        '''Function to find the torques to be commanded to the drone'''
        self._torques = np.array([self._phi_controller.get_input(),
                                  self._theta_controller.get_input(),
                                  self._psi_controller.get_input()])

        self._torques[0] = self.__clamp(self._torques[0], 
                                        -self._MAX_TORQUE_XY, self._MAX_TORQUE_XY)
        self._torques[1] = self.__clamp(self._torques[1], 
                                        -self._MAX_TORQUE_XY, self._MAX_TORQUE_XY)
        self._torques[2] = self.__clamp(self._torques[2], 
                                        -self._MAX_TORQUE_Z, self._MAX_TORQUE_Z)
                                

    def set_theta_states(self, theta, theta_vel):
        '''Set the states of the theta axis UDE controller'''
        self._theta_controller.set_states(theta, theta_vel)

    def set_phi_states(self, phi, phi_vel):
        '''Set the states of the y axis UDE Controller'''
        self._phi_controller.set_states(phi, phi_vel)

    def set_psi_states(self, psi, psi_vel):
        '''Set the states of the z axis UDE Controller'''
        self._psi_controller.set_states(psi, psi_vel)

    def get_torques(self):
        '''Get the torques to be commanded to the drone'''
        return self._torques

    def initialize_inner_loop_controller(self, gains, init_states, tau):
        '''Initialize the controllers'''
        self.__initialize_phi_controller(gains[0], init_states[0], tau[0])
        self.__initialize_theta_controller(gains[1], init_states[1], tau[1])
        self.__initialize_psi_controller(gains[2], init_states[2], tau[2])

    def __sensor_callback(self, msg):
        self._cur_angles = [msg.roll, msg.pitch, msg.yaw]
        self._cur_omega = [msg.gyroX, msg.gyroY, msg.gyroZ]

    def __desired_att_callback(self, msg):
        self._ref_att[0] = msg.phi
        self._ref_att[1] = msg.theta
        self._ref_att[2] = msg.psi

    def update_inner_loop_controller(self):
        '''Update the outer loop controller'''
        
        self._phi_controller.set_states(self._cur_angles[0], self._cur_omega[0])
        self._theta_controller.set_states(self._cur_angles[1], self._cur_omega[1])
        self._psi_controller.set_states(self._cur_angles[2], self._cur_omega[2])

        p, q, r = self._cur_omega

        phi_a2 = q*r*(self._I[2] - self._I[1]) / (p*self._I[0])
        theta_a2 = p*r*(self._I[0] - self._I[2]) / (q*self._I[1])
        psi_a2 = p*q*(self._I[1] - self._I[0]) / (r*self._I[2])

        self._phi_controller.set_model_params(0, phi_a2, 1/self._I[0])
        self._theta_controller.set_model_params(0, theta_a2, 1/self._I[1])
        self._psi_controller.set_model_params(0, psi_a2, 1/self._I[2])

        self._phi_controller.update_controller()
        self._theta_controller.update_controller()
        self._psi_controller.update_controller()

        self.__calculate_torques()


def main():
    """Compute and publish values of commanded torques to a suitable topic.
    The reference values of desired angles are subscribed from 
    /commander/desired_attitude
    """

    torque_pub = rospy.Publisher('/commander/torques', TorqueMsg, queue_size=15)
    torque_msg = TorqueMsg()
    rospy.init_node('inner_loop_controller', anonymous=True)

    # str8 from sim
    gains = [[20, 100],
             [20, 100],
             [20, 100]]
    init_states = [[0, 0],
                   [0, 0],
                   [0, 0]]
    tau = [0.1,
           0.1,
           0.1]

    ILC = InnerLoopController(DroneParams())
    ILC.initialize_inner_loop_controller(gains, init_states, tau)

    # Inner loop runs at 1k Hz
    rate = rospy.Rate(1000)

    while not rospy.is_shutdown():
        ILC.update_inner_loop_controller()
        
        t = ILC.get_torques()
        torque_msg.torque_x = t[0]
        torque_msg.torque_y = t[1]
        torque_msg.torque_z = t[2]

        torque_pub.publish(torque_msg)

        rate.sleep()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
