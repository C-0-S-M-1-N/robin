#include "outtake/arm.hpp"
#include "SwerveImpl.hpp"
#include "vex_global.h"
#include "vex_thread.h"
#include "vex_units.h"

vex::motor leftArm(vex::PORT14), rightArm(vex::PORT15);
VexLib::PIDFController armPid({0.1, 0.001, 0});
extern float VOLTAGE;
double zrot, xrot;
vex::mutex rotMutex;

void setArmAngles(double zRot, double xRot){
    rotMutex.lock();
    zrot = zRot;
    xrot = xRot;
    rotMutex.unlock();
}

void updateArm(){
    rotMutex.lock();
    double a1 = zrot - xrot;
    double a2 = zrot + xrot;
    rotMutex.unlock();

    double pright = armPid.getPowerOutputWithVelo(a1 - rightArm.position(vex::rotationUnits::raw), rightArm.velocity(vex::dps));
    double pleft = armPid.getPowerOutputWithVelo(a2 - leftArm.position(vex::rotationUnits::raw), leftArm.velocity(vex::dps));

    leftArm.spin(vex::fwd, pleft * VOLTAGE, vex::volt);
    rightArm.spin(vex::fwd, pright * VOLTAGE, vex::volt);
}

void initArm(){
    leftArm.setBrake(vex::brakeType::hold);
    rightArm.setBrake(vex::brakeType::hold);
}

