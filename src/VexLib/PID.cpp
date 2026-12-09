#include "VexLib/PID.hpp"
#include "VexLib/Units.hpp"
#include "VexLib/VexLib.hpp"
#include "VexLib/math.hpp"

VexLib::PIDFController::PIDFController(VexLib::PIDFCoefficients pidfc):
		coeff{pidfc}, Isum{0}, minSO{-1}, maxSO{1}, frequency{50}{}

void VexLib::PIDFController::setControllerFrequency(double f){ frequency = f; }

void VexLib::PIDFController::setMaxSystemOutput(double min, double max){
	minSO = min;
	maxSO = max;
}

void VexLib::PIDFController::resetTracking(){ Isum = 0; }

double VexLib::PIDFController::getPowerOutputWithVelo(double error, double velocity){
	if(lastTime < 0) lastTime = getElapsedTime(TimeUnits::s);
	if(getElapsedTime(TimeUnits::s) - lastTime < 1.0 / frequency)
		return lastReturn;

	double P = error * coeff.P;
	double I = error * (getElapsedTime(TimeUnits::s) - lastTime) * coeff.I;
	double D = velocity * coeff.D;
	
	double ret = P + Isum + D + coeff.F * sgn(error);
	
	// clamping
	bool clamp = true;
	if(ret > maxSO) ret = maxSO;
	else if(ret < minSO) ret = minSO;
	else clamp = false;

	if(!(clamp && error * ret > 0)) Isum += I;	 // unsaturared controller

	lastReturn = ret;
	lastTime = getElapsedTime(TimeUnits::s);

	return ret;

}

double VexLib::PIDFController::getPowerOutput(double error){
	double deltaTime = getElapsedTime(TimeUnits::s) - lastDtime;
	lastDtime= getElapsedTime(TimeUnits::s);
	double r = getPowerOutputWithVelo(error, (error - lastError) / deltaTime);
	lastError = error;
	return r;
}

void VexLib::PIDFController::setPIDFCoefficinet(PIDFCoefficients c){ coeff = c; }


