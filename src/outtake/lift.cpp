#include "outtake/lift.hpp"
#include "VexLib/PID.hpp"
#include "vex_global.h"
#include "vex_motor.h"
#include "vex_thread.h"
#include "vex_units.h"

extern float VOLTAGE;

vex::motor left(vex::PORT15), right(vex::PORT17);
VexLib::PIDFController pid({0.15, 0.002, 0, 0.02});
double targetPose = 0;

vex::mutex tpMutex;

void initLift(){
    left.setBrake(vex::brakeType::hold);
    right.setBrake(vex::brakeType::hold);
}

void setLiftPose(double pose){
    tpMutex.lock();
    targetPose = pose; 
    tpMutex.unlock();
}

void updateLift(){
    tpMutex.lock();
    double tp = targetPose;
    tpMutex.unlock();

    double setVoltage = VOLTAGE * pid.getPowerOutputWithVelo(tp - left.position(vex::rotationUnits::raw), left.velocity(vex::velocityUnits::dps));

    right.spin(vex::forward, setVoltage, vex::volt);
    left.spin(vex::reverse, setVoltage, vex::volt);
}
