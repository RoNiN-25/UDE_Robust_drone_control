/*
 * UDE.h
 *
 *  Created on: 13-Sep-2021
 *      Author: Aravind S
 */

#ifndef SRC_MAIN_UDE_H_
#define SRC_MAIN_UDE_H_

#include "Utils.h"
#include "params.h"
#include "stdint.h"

class UDE {
public:
	UDE();
	void UpdatePosController();
	void UpdateAttController();
	void UpdateLinPosData(float x, float y, float z);
	void UpdateLinVelData(float x_dot, float y_dot, float z_dot);
	void UpdateAngPosData(float phi, float theta, float psi);
	void UpdateAngVelData(float p, float q, float r);
	int motor_5_pwm, motor_6_pwm, motor_7_pwm, motor_8_pwm;

private:

	void UpdateMotorPWM();
	void cross(float* a, float* b, float* c);

	void clamp(float* x, float lb, float ub);

	float k1_pos_, k2_pos_, k1_att_, k2_att_;
	float Thrust_, Tx_, Ty_, Tz_;
	float tau_pos_, tau_att_;
	float prev_nu_x_, prev_nu_y_, prev_nu_z_;
	float prev_nu_phi_, prev_nu_theta_, prev_nu_psi_;

	float x_, y_, z_, x_dot_, y_dot_, z_dot_;
	float prev_x_dot_, prev_y_dot_, prev_z_dot_;
	float phi_, theta_, psi_, p_, q_, r_;

	float x_ref_, y_ref_, z_ref_;
	float x_ref_dot_, y_ref_dot_, z_ref_dot_;
	float phi_ref_, theta_ref_, psi_ref_;

	uint32_t prev_time_pos_, prev_time_att_;
	params params_;
	max_values max_values_;

};




#endif /* SRC_MAIN_UDE_H_ */
