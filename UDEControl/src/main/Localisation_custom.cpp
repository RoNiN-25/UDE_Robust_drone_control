/*
 * localisation.cpp
 *
 *  Created on: 14-Sep-2021
 *      Author: Aravind S
 */
#include "Localisation_custom.h"
#include "unistd.h"

Localisation_custom::Localisation_custom() {
	prev_x_vel_ = 0; prev_y_vel_ = 0; prev_z_vel_ = 0;
	prev_x_ = 0; prev_y_ = 0; prev_z_ = 0;
	prev_x_acc_ = 0; prev_y_acc_ = 0; prev_z_acc_ = 0;
	prev_time_ = 0;
}

void Localisation_custom::resetLocaliser() {
	prev_x_vel_ = 0; prev_y_vel_ = 0; prev_z_vel_ = 0;
	prev_x_ = 0; prev_y_ = 0; prev_z_ = 0;
	prev_x_acc_ = 0; prev_y_acc_ = 0; prev_z_acc_ = 0;
	prev_time_ = 0;
}

void Localisation_custom::caliberateLocaliser() {
	Interval T9;
	T9.reset();
	int i = 0;
	while(i < 375) {
		bool flag = T9.set(1, true);
		if (flag) {
			bias_x_ += getPos(X);
			bias_y_ += getPos(Y);
			bias_z_ += getPos(Z);
			i++;
		}
	}
	bias_x_ /= 375;
	bias_y_ /= 375;
	bias_z_ /= 375;
}

float Localisation_custom::getPos(axis_e axis) {
	uint32_t now = micros();
	float dt = (now - prev_time_) * 1e-6;
	prev_time_ = now;
	float curr_vel = Velocity.get(axis) * 1e-2;
	if (axis == X) {
		float a_now = (curr_vel - prev_x_vel_)/dt;
		float a = (a_now + prev_x_acc_)/2;
		float ds = prev_x_vel_ * dt + 0.5*a*dt*dt;
		prev_x_ += ds;
		prev_x_vel_ = curr_vel;
		prev_x_acc_ = a;
		return prev_x_ - bias_x_;
	} else if (axis == Y) {
		float a_now = (curr_vel - prev_y_vel_)/dt;
		float a = (a_now + prev_y_acc_)/2;
		float ds = prev_y_vel_ * dt + 0.5*a*dt*dt;
		prev_y_ += ds;
		prev_y_vel_ = curr_vel;
		prev_y_acc_ = a;
		return prev_y_ - bias_y_;
	} else if (axis == Z) {
		float a_now = (curr_vel - prev_z_vel_)/dt;
		float a = (a_now + prev_z_acc_)/2;
		float ds = prev_z_vel_ * dt + 0.5*a*dt*dt;
		prev_z_ += ds;
		prev_z_vel_ = curr_vel;
		prev_z_acc_ = a;
		return prev_z_ - bias_z_;
	} else {
		return 0;
	}
}


