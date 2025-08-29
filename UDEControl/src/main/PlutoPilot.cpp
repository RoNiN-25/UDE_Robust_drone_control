// Do not remove the include below
#include "PlutoPilot.h"
#include "Utils.h"
#include "User.h"
#include "Estimate.h"
#include "Sensor.h"
#include "Motor.h"

#include "math.h"

#include "UDE.h"
#include "Localisation_custom.h"

Localisation_custom localiser;
UDE controller;
Interval T5;
//The setup function is called once at PlutoX's hardware startup
void plutoInit()
{
//Add your hardware initialization code here
	LED.flightStatus(DEACTIVATE);
	setUserLoopFrequency(5); // Runs loop at 200Hz

}




//The function is called once before plutoLoop() when you activate developer mode
void onLoopStart()
{
//Do your one time stuff here
	localiser.resetLocaliser();
	localiser.caliberateLocaliser();
	Motor.init(M5); Motor.init(M6); Motor.init(M7); Motor.init(M8);
	T5.reset();

}



//The loop function is called in an endless loop
void plutoLoop()
{
//Add your repeated code here
	bool flag = T5.set(50, true);
	if(flag) {
		float posX = localiser.getPos(X);
		float posY = localiser.getPos(Y);
		float posZ = localiser.getPos(Z);

		if (fabsf(posX) > 0.1) LED.set(RED, ON);
			else LED.set(RED, OFF);

		if (fabsf(posY) > 0.1) LED.set(BLUE, ON);
			else LED.set(BLUE, OFF);

		if (posZ > 1.05 && posZ < 0.95) LED.set(GREEN, ON);
			else LED.set(GREEN, OFF);


		float velX = Velocity.get(X) * 1e-2;
		float velY = Velocity.get(Y) * 1e-2;
		float velZ = Velocity.get(Z) * 1e-2;

		controller.UpdateLinPosData(posX, posY, posZ);
		controller.UpdateLinVelData(velX, velY, velZ);
		controller.UpdatePosController();
	}
	float phi = Angle.get(AG_ROLL) * deciDeg2rad;
	float theta = Angle.get(AG_PITCH) * deciDeg2rad;
	float psi = Angle.get(AG_YAW) * deciDeg2rad;

	float p = Rate.get(X) * deciDeg2rad;
	float q = Rate.get(Y) * deciDeg2rad;
	float r = Rate.get(Z) * deciDeg2rad;

	controller.UpdateAngPosData(phi, theta, psi);
	controller.UpdateAngVelData(p, q, r);
	controller.UpdateAttController();

	Motor.set(M5, controller.motor_5_pwm);
	Motor.set(M6, controller.motor_6_pwm);
	Motor.set(M7, controller.motor_7_pwm);
	Motor.set(M8, controller.motor_8_pwm);
}



//The function is called once after plutoLoop() when you deactivate developer mode
void onLoopFinish()
{
//Do your cleanup stuff here
	LED.set(RED, OFF);
	LED.set(BLUE, OFF);
	LED.set(GREEN, OFF);
}




