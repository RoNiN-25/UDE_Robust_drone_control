/*
 * UDE.cpp
 *
 *  Created on: 13-Sep-2021
 *      Author: Aravind S
 */
#include "UDE.h"
#include "math.h"

UDE::UDE() {
	motor_5_pwm = 0; motor_6_pwm = 0; motor_7_pwm = 0; motor_8_pwm = 0;
	k1_pos_ = 1; k2_pos_ = 1; k1_att_ = 1; k2_att_ = 1;
	Thrust_ = 0; Tx_ = 0; Ty_ = 0; Tz_ = 0;
	x_ref_ = 0; y_ref_ = 0; z_ref_ = 1; psi_ref_ = 0;
	x_ref_dot_ = 0; y_ref_dot_ = 0; z_ref_dot_ = 0;
	prev_time_pos_ = 0; prev_time_att_ = 0;
	prev_x_dot_ = 0; prev_y_dot_ = 0; prev_z_dot_ = 0;
	prev_nu_x_ = 0; prev_nu_y_ = 0; prev_nu_z_ = 0;
	prev_nu_phi_ = 0; prev_nu_theta_ = 0; prev_nu_psi_ = 0;
}

void UDE::UpdateLinPosData(float x, float y, float z) {
	x_ = x;
	y_ = y;
	z_ = z;
}

void UDE::UpdateLinVelData(float x_dot, float y_dot, float z_dot) {
	x_dot_ = x_dot;
	y_dot_ = y_dot;
	z_dot_ = z_dot;
}

void UDE::UpdateAngPosData(float phi, float theta, float psi) {
	phi_ = phi;
	theta_ = theta;
	psi_ = psi - 0.785;
}

void UDE::UpdateAngVelData(float p, float q, float r) {
	p_ = p;
	q_ = q;
	r_ = r;
}

void UDE::UpdatePosController() {
	float x_err = x_ - x_ref_; float x_dot_err = x_dot_ - x_ref_dot_;
	float y_err = y_ - y_ref_; float y_dot_err = y_dot_ - y_ref_dot_;
	float z_err = z_ - z_ref_; float z_dot_err = z_dot_ - z_ref_dot_;

	float nu_x = 0 - k1_pos_*x_dot_err - k2_pos_*x_err;
	float nu_y = 0 - k1_pos_*y_dot_err - k2_pos_*y_err;
	float nu_z = 0 - k1_pos_*z_dot_err - k2_pos_*z_err;

	uint32_t now = micros();
	float dt = (now - prev_time_pos_)*1e-6;
	prev_time_pos_ = now;

	prev_nu_x_ += (nu_x - prev_nu_x_)*dt;
	prev_nu_y_ += (nu_y - prev_nu_y_)*dt;
	prev_nu_z_ += (nu_z - prev_nu_z_)*dt;

	float ud_x = (-1/tau_pos_) * (x_dot_ - prev_nu_x_);
	float ud_y = (-1/tau_pos_) * (y_dot_ - prev_nu_y_);
	float ud_z = (-1/tau_pos_) * (z_dot_ - prev_nu_z_);

	float f_virtual_x = params_.mass * (nu_x + ud_x);
	float f_virtual_y = params_.mass * (nu_y + ud_y);
	float f_virtual_z = params_.mass * (params_.gravity + nu_z + ud_z);

	float norm = sqrtf(powf(f_virtual_x, 2) + powf(f_virtual_y, 2) + powf(f_virtual_z, 2));
	float Zb[] = {f_virtual_x/norm, f_virtual_y/norm, f_virtual_z/norm};
	float Xc[] = {cosf(psi_ref_), sinf(psi_ref_), 0};
	float Yb[3]; cross(&Zb[0], &Xc[0], &Yb[0]);
	norm = sqrtf(powf(Yb[0], 2) + powf(Yb[1], 2) + powf(Yb[2], 2));
	Yb[0] = Yb[0]/norm; Yb[1] = Yb[1]/norm; Yb[2] = Yb[2]/norm;
	float Xb[3]; cross(&Yb[0], &Zb[0], &Xb[0]);

	phi_ref_ = atan2f(Yb[2], sqrtf(powf(Xb[2], 2) + powf(Zb[2], 2)));
	theta_ref_ = atan2f(-Xb[2], Zb[2]);
	Thrust_ = f_virtual_z;

	clamp(&phi_ref_, -max_values_.angle, max_values_.angle);
	clamp(&theta_ref_, -max_values_.angle, max_values_.angle);
	clamp(&Thrust_, 0, max_values_.thrust);
}

void UDE::cross(float* a, float* b, float* c) {
	c[0] = a[1] * b[2] - a[2] * b[1];
	c[1] = a[2] * b[0] - a[0] * b[2];
	c[2] = a[0] * b[1] - a[1] * b[0];
}

void UDE::clamp(float* x, float lb, float ub) {
	if (*x > ub) *x = ub;
	if (*x < lb) *x = lb;
}

void UDE::UpdateAttController() {
	float phi_err = phi_ - phi_ref_;
	float theta_err = theta_ - theta_ref_;
	float psi_err = psi_ - psi_ref_;

	float nu_phi = 0 - k1_att_ * p_ - k2_att_ * phi_err;
	float nu_theta = 0 - k1_att_ * q_ - k2_att_ * theta_err;
	float nu_psi = 0 - k1_att_ * r_ - k2_att_ * psi_err;

	uint32_t now = micros();
	float dt = (now - prev_time_att_)*1e-6;
	prev_time_att_ = now;

	prev_nu_phi_ += (nu_phi - prev_nu_phi_)*dt;
	prev_nu_theta_ += (nu_theta - prev_nu_theta_)*dt;
	prev_nu_psi_ += (nu_psi - prev_nu_psi_)*dt;

	float ud_phi = (-1/tau_att_) * (p_ - prev_nu_phi_);
	float ud_theta = (-1/tau_att_) * (q_ - prev_nu_theta_);
	float ud_psi = (-1/tau_att_) * (r_ - prev_nu_psi_);

	// phi
	float ua = q_*r_*(params_.Izz - params_.Iyy) / params_.Ixx;
	Tx_ = params_.Ixx * (ua + nu_phi + ud_phi);
	// theta
	ua = p_*r_*(params_.Ixx - params_.Izz) / params_.Iyy;
	Ty_ = params_.Iyy * (ua + nu_theta + ud_theta);
	// psi
	ua = p_*q_*(params_.Iyy - params_.Ixx) / params_.Izz;
	Tz_ = params_.Izz * (ua + nu_psi + ud_psi);

	clamp(&Tx_, -max_values_.Txy, max_values_.Txy);
	clamp(&Ty_, -max_values_.Txy, max_values_.Txy);
	clamp(&Tz_, -max_values_.Tz, max_values_.Tz);

	UpdateMotorPWM();
}

void UDE::UpdateMotorPWM() {
	// Convert Thrust and toque to Motor PWM
	float x1 = Thrust_/params_.force_coeff;
	float x2 = Tx_/(params_.force_coeff * params_.length);
	float x3 = Ty_/(params_.force_coeff * params_.length);
	float x4 = Tz_/params_.moment_coeff;

	// Motor rotational speeds in rpm
	float rpm1 = rad_s2rpm * sqrtf(0.25*x1 - 0.5*x3 + 0.25*x4);
	float rpm2 = rad_s2rpm * sqrtf(0.25*x1 + 0.5*x2 - 0.25*x4);
	float rpm3 = rad_s2rpm * sqrtf(0.25*x1 + 0.5*x3 + 0.25*x4);
	float rpm4 = rad_s2rpm * sqrtf(0.25*x1 - 0.5*x2 - 0.25*x4);
	clamp(&rpm1, 0, params_.max_rpm);
	clamp(&rpm2, 0, params_.max_rpm);
	clamp(&rpm3, 0, params_.max_rpm);
	clamp(&rpm4, 0, params_.max_rpm);

	// Map RPM to PWM
	motor_6_pwm = static_cast<int>(900 + 0.03667*rpm1);
	motor_8_pwm = static_cast<int>(900 + 0.03667*rpm2);
	motor_7_pwm = static_cast<int>(900 + 0.03667*rpm3);
	motor_5_pwm = static_cast<int>(900 + 0.03667*rpm4);
}


