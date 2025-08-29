/*
 * Localisation.h
 *
 *  Created on: 14-Sep-2021
 *      Author: Aravind S
 */

#ifndef SRC_MAIN_LOCALISATION_CUSTOM_H_
#define SRC_MAIN_LOCALISATION_CUSTOM_H_

#include "stdint.h"
#include "math.h"
#include "Estimate.h"
#include "Utils.h"

class Localisation_custom {
public:
	Localisation_custom();
	float getPos(axis_e axis);
	void resetLocaliser();
	void caliberateLocaliser();
private:
	float bias_x_, bias_y_, bias_z_;
	float prev_x_, prev_y_, prev_z_;
	float prev_x_vel_, prev_y_vel_, prev_z_vel_;
	float prev_x_acc_, prev_y_acc_, prev_z_acc_;
	uint32_t prev_time_;
};




#endif /* SRC_MAIN_LOCALISATION_CUSTOM_H_ */
