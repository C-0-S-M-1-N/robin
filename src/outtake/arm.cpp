#include "outtake/arm.hpp"
#include "SwerveImpl.hpp"
#include "VexLib/Motion.hpp"
#include "VexLib/Units.hpp"
#include "VexLib/VexLib.hpp"
#include "vex_global.h"
#include "vex_thread.h"
#include "vex_units.h"
#include <cmath>

static const double ACC = 360 * 10, MV = 360 * 100, DECC = 360 * 3;
static const double lock = -8;

vex::motor leftArm(vex::PORT2), rightArm(vex::PORT3);
VexLib::PIDFController armPid({.P = 0.02, .I = 0.00, .D = 0.00002}), armPid2({.P = 0.02, .I = 0.00, .D = 0.00002});
extern float VOLTAGE;
double zrot, xrot;
static double lastzRot, lastxRot;
vex::mutex rotMutex;
static double timeProfile = 0;

inline double sign(double x){
    return x < 0 ? -1 : 1;
}

void setArmAngles(double zRot, double xRot){
    rotMutex.lock();
    lastxRot = xrot;
    lastzRot = zrot;
    zrot = zRot;
    xrot = xRot;
    timeProfile = getElapsedTime(VexLib::s);
    rotMutex.unlock();
}

void updateArm(){
    //rotMutex.lock();
    double xrotUsed = VexLib::getTrapezoidalPosition(ACC, DECC, MV, lastxRot, xrot, getElapsedTime(VexLib::s) - timeProfile);
    double zrotUsed = VexLib::getTrapezoidalPosition(ACC, DECC, MV, lastzRot, zrot, getElapsedTime(VexLib::s) - timeProfile);
    double a1 = xrotUsed - zrotUsed - lock;
    double a2 = xrotUsed + zrotUsed + lock;
    //rotMutex.unlock();
    double pright = armPid.getPowerOutput(a1 - rightArm.position(vex::rotationUnits::deg));
    double pleft = armPid2.getPowerOutput(a2 - leftArm.position(vex::rotationUnits::deg));

    leftArm.spin(vex::fwd, pleft * VOLTAGE, vex::volt);
    rightArm.spin(vex::fwd, pright * VOLTAGE, vex::volt);
}

void initArm(){
    leftArm.setBrake(vex::brakeType::brake);
    rightArm.setBrake(vex::brakeType::brake);
}

