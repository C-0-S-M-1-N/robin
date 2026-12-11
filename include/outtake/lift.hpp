#ifndef outtake_lift_hpp
#define outtake_lift_hpp

#include "VexLib/PID.hpp"
#include "vex.h"
extern vex::motor left, right;
extern VexLib::PIDFController lift_controller;

void setLiftPose(double pose);
void updateLift();
void initLift();

#endif
