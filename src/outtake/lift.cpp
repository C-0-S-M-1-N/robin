#include "outtake/lift.hpp"
#include "VexLib/Motion.hpp"
#include "VexLib/PID.hpp"
#include "VexLib/Units.hpp"
#include "VexLib/VexLib.hpp"
#include "vex_global.h"
#include "vex_motor.h"
#include "vex_thread.h"
#include "vex_units.h"

extern float VOLTAGE;

static const double ACC = 360 * 30, MV = 360 * 10, DECC = 360 * 20;

vex::motor left(vex::PORT5), right(vex::PORT7);
VexLib::PIDFController pid({0.015, 0, 0, 0});
double targetPose = 0;
static double lastTargetPose = 0, timeSaved;

vex::mutex tpMutex;

void initLift(){
    //left.setBrake(vex::brakeType::hold);
    //right.setBrake(vex::brakeType::hold);

    setLiftPose(0);
}

void setLiftPose(double pose){
    timeSaved = getElapsedTime(VexLib::s);
    tpMutex.lock();
    lastTargetPose = targetPose;
    targetPose = pose; 
    tpMutex.unlock();
}

void updateLift(){
    tpMutex.lock();
    double tp = VexLib::getTrapezoidalPosition(ACC, DECC, MV, lastTargetPose, targetPose, getElapsedTime(VexLib::s) - timeSaved);
    tpMutex.unlock();

    double setVoltage = VOLTAGE * pid.getPowerOutputWithVelo(tp - right.position(vex::rotationUnits::deg), left.velocity(vex::velocityUnits::dps));

    right.spin(vex::forward, setVoltage, vex::volt);
    left.spin(vex::reverse, setVoltage, vex::volt);
}
