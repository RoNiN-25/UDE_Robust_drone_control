// Do not remove the include below
#include "PlutoPilot.h"
#include "Utils.h"
#include "Estimate.h"

#include "math.h"
#include "Localisation_custom.h"

Interval T5;
Localisation_custom localiser;

//The setup function is called once at PlutoX's hardware startup
void plutoInit()
{
//Add your hardware initialization code here
	LED.flightStatus(DEACTIVATE);

}




//The function is called once before plutoLoop() when you activate developer mode
void onLoopStart()
{
//Do your one time stuff here
	T5.reset();
	localiser.resetLocaliser();
	localiser.caliberateLocaliser();
}



//The loop function is called in an endless loop
void plutoLoop()
{
//Add your repeated code here
	float pos = localiser.getPos(Z);
	if (fabsf(pos) < 0.05 ) {
		LED.set(RED, ON);
		LED.set(GREEN, OFF);
		LED.set(BLUE,OFF);
	} else if (fabsf(pos) > 1) {
		LED.set(BLUE, ON);
		LED.set(GREEN,OFF);
		LED.set(RED,OFF);
	}
	else {
		LED.set(RED, OFF);
		LED.set(BLUE, OFF);
		LED.set(GREEN, ON);
	}
}



//The function is called once after plutoLoop() when you deactivate developer mode
void onLoopFinish()
{
//Do your cleanup stuff here
	LED.set(RED, OFF);
	LED.set(BLUE, OFF);
	LED.set(GREEN, OFF);


}




