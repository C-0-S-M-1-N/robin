#include "SwerveImpl.hpp"
#include "USB.h"
#include "VexLib/Localizer.hpp"
#include "VexLib/SwerveKinematics.hpp"
#include "VexLib/Units.hpp"
#include "VexLib/VexLib.hpp"
#include "debug.hpp"
#include "outtake/arm.hpp"
#include "outtake/lift.hpp"
#include "readFromPI.hpp"
#include "vex.h"
#include "vex_controller.h"
#include "vex_global.h"
#include "vex_thread.h"
#include "Inits.hpp"
#include "vex_units.h"
#include <ios>
#include <memory>
using VexLib::Pose2D;

#define vexlib_to_rad(x) VexLib::convertAngles(VexLib::deg, VexLib::rad, x)
#define BACK_OFF vexlib_to_rad(-74)
#define LEFT_OFF vexlib_to_rad(135.8)
#define RIGHT_OFF vexlib_to_rad(120)

vex::brain Brain;

double getElapsedTime(VexLib::TimeUnits t){
    return VexLib::convertTime(VexLib::us, t, Brain.Timer.systemHighResolution());
}

// dont worry about freeing this, the program will terminate early so the kernel will free them
VexLib::Swerve* kinematics;
DiffyPod* pod[3];
VexLib::Localizer* localizer;
float VOLTAGE;

void updateSwerve(const Pose2D& dir){
    pod[0]->setAngle(VexLib::rad, getAngle(POD_BACK) - BACK_OFF);
    pod[1]->setAngle(VexLib::rad, (getAngle(POD_RIGHT) - RIGHT_OFF));
    pod[2]->setAngle(VexLib::rad, (getAngle(POD_LEFT) - LEFT_OFF));
    
    kinematics->drive(dir);
}

extern vex::rotation parallel, 
              perpendicular;


double xr, zr;
void printArmData(){
    while(1){
        uout << leftArm.position(vex::deg) << ", " << rightArm.position(vex::deg) << std::endl;
        vex::wait(20, vex::msec);
    }
}

extern double targetPose;
void printLiftData(){
    while(1){
        uout << left.position(vex::rotationUnits::deg) << ", " << targetPose << std::endl;
        vex::wait(20, vex::msec);
    }
}

int main(){
    VOLTAGE = Brain.Battery.voltage(vex::volt);
    initLocalizer();
    initSwerve();
    vex::thread piDataRead = vex::thread(readData);
    vex::thread localizerUpdate = vex::thread([](){ while(1) localizer->update(); });
    //vex::thread armUpdate = vex::thread([](){ while(1) updateArm(); });
    //vex::thread liftUpdate = vex::thread([](){ while(1) updateLift(); });
    vex::controller c(vex::primary);
    //vex::thread read = vex::thread(printLiftData);
    //setArmAngles(-90, 0);
    while(1){
        Brain.Screen.setCursor(1, 1);
        
        Pose2D p = {c.Axis3.position() / 100.0, c.Axis4.position() / 100.0, c.Axis1.position() / 100.0};

        //updateArm();
        //updateSwerve(p);
        debugLocalizerData(Brain);
        debugSwerveData(Brain);
        updateSwerve(p);
        //vex::wait(20, vex::msec);
    }
}
