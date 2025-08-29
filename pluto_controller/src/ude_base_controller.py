#!/usr/bin/env python
'''2nd order UDE controller base class'''

from integral import ForwardEuler

class UDEBaseController:
    '''2nd order UDE controller'''
    def __init__(self):
        self._a1 = 0
        self._a2 = 0
        self._b = 0
        self._x1 = 0
        self._x2 = 0
        self._k1 = 1
        self._k2 = 1
        self._u = 0
        self._tau = 1

        self._const_ua = None

        # reference traj is None initially, higher level control logic must
        # use its setter before calling update_controller
        self._ref = None
        # 0 is the initial condition for nu and 0.01 is dt
        self._integral_nu = ForwardEuler(0, 0.01)

        self._ua = 0
        self._nu = 0
        self._ud = 0

    def set_gains(self, k1, k2):
        '''Function to set gain'''
        self._k1 = k1
        self._k2 = k2

    def set_model_params(self, a1, a2, b):
        '''Function to set model params'''
        self._a1 = a1
        self._a2 = a2
        self._b = b

    def set_states(self, x1, x2):
        '''Function to set states'''
        self._x1 = x1
        self._x2 = x2

    def set_tau(self, tau):
        '''Function to set tau'''
        self._tau = tau

    def set_reference(self, ref):
        '''Setter for changing reference trajectories'''
        self._ref = ref

    def set_const_ua(self, ua):
        self._const_ua = ua

    def get_gains(self):
        '''Function to get the gains'''
        return [self._k1, self._k2]

    def get_model_params(self):
        '''Function to get model params'''
        return [self._a1, self._a2, self._b]

    def get_states(self):
        '''Function to get states'''
        return [self._x1, self._x2]

    def get_reference(self):
        '''Getter for changing reference trajectories'''
        return self._ref

    def get_tau(self):
        '''Function to get tau'''
        return self._tau

    def get_ua(self):
        '''Function to return ua'''
        return self._ua

    def get_nu(self):
        '''Function to return nu'''
        return self._nu

    def get_input(self):
        '''Function to get the input value'''
        return self._u

    def __calculate_ua(self):
        '''Function to calculate ua'''
        if not self._const_ua:
            self._ua = -self._a1*self._x1 - self._a2*self._x2
        else:
            self._ua = self._const_ua

    def __calculate_nu(self):
        '''Function to calculate nu'''
        if not self._ref:
            self._nu = -self._k1*self._x1 - self._k2*self._x2
        else:
            self._nu = -self._k1*(self._x1 - self._ref[0]) - self._k2*(self._x2 - self._ref[1])

    def __calculate_ud(self):
        '''Function to calculate ud'''
        self._ud = (-1/self._tau) * (self._x2 - self._integral_nu(self._ud))

    def __calculate_u(self):
        '''Function to calculate the input'''
        self._u = (1/self._b) * (self._ua + self._nu + self._ud)

    def update_controller(self):
        '''Function to update the controller'''
        self.__calculate_ua()
        self.__calculate_nu()
        self.__calculate_ud()
        self.__calculate_u()
