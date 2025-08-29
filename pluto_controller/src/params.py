#! /usr/bin/env python

class DroneParams:
    '''Class to store hardcoded physical parameters of the drone'''
    def __init__(self):
        self.mass = 56e-3
        self.length = 65e-3
        self.MAX_RPM = 3e4
        self.gravity = 10
        self.moments_of_inertia = [6.5e-5, 6.21e-5, 1.18e-4]
        self.force_coeff = 2.83e-8
        self.moment_coeff = 1.55e-10
        self.MAX_THRUST = 1.1172
        self.MAX_TORQUE_XY = 1.81e-2
        self.MAX_TORQUE_Z = 3.1e-3
