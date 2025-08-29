/*
 * params.h
 *
 *  Created on: 14-Sep-2021
 *      Author: Aravind S
 */

#ifndef SRC_MAIN_PARAMS_H_
#define SRC_MAIN_PARAMS_H_

struct params {
	static const float mass = 56e-3; //kg
	static const float gravity = 9.81; //m/s^2
	static const float length = 65e-3; //m
	static const float Ixx = 6.5e-5;
	static const float Iyy = 6.21e-5;
	static const float Izz = 1.18e-4;
	static const float force_coeff = 2.83e-8;
	static const float moment_coeff = 1.55e-10;
	static const float max_rpm = 30000;
};

struct max_values {
	static const float angle = 0.785; //radians
	static const float thrust = 1.1172 ;//N
	static const float Txy = 1.81e-2;
	static const float Tz = 3.1e-3;
};

static const float rad_s2rpm = 9.549297;


#endif /* SRC_MAIN_PARAMS_H_ */
