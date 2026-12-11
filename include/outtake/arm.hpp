#ifndef outtake_arm_hpp
#define outtake_arm_hpp

#include "VexLib/PID.hpp"
#include "vex.h"
extern vex::motor leftArm, rightArm;
extern VexLib::PIDFController armPid;

void setArmAngles(double zRot, double xRot);
void updateArm();
void initArm();

#endif
