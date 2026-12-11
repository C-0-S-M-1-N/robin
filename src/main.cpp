#include "SwerveImpl.hpp"
#include "USB.h"
#include "VexLib/Localizer.hpp"
#include "VexLib/SwerveKinematics.hpp"
#include "VexLib/Units.hpp"
#include "VexLib/VexLib.hpp"
#include "readFromPI.hpp"
#include "vex.h"
#include "vex_controller.h"
#include "vex_global.h"
#include "vex_thread.h"
#include "Inits.hpp"
#include <ios>
using VexLib::Pose2D;

#define vexlib_to_rad(x) VexLib::convertAngles(VexLib::deg, VexLib::rad, x)
#define BACK_OFF vexlib_to_rad(-74)
#define LEFT_OFF vexlib_to_rad(133.8)
#define RIGHT_OFF vexlib_to_rad(120)

vex::brain Brain;

double getElapsedTime(VexLib::TimeUnits t){
    return VexLib::convertTime(VexLib::us, t, Brain.Timer.systemHighResolution());
}

// dont worry about freeing this, the program will terminate early so this will be destroyed
// by the kernel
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

int main(){
    VOLTAGE = Brain.Battery.voltage(vex::volt);
    initLocalizer();
    initSwerve();
    vex::thread t = vex::thread(readData);
    vex::controller c(vex::primary);

    while(1){
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.clearLine(1);
        Brain.Screen.clearLine(2);
        Brain.Screen.clearLine(3);
        Brain.Screen.clearLine(4);

        Brain.Screen.print("a1: %lf", getAngle(POD_BACK, VexLib::deg));
        Brain.Screen.newLine();

        Brain.Screen.print("a2: %lf", getAngle(POD_LEFT, VexLib::deg));
        Brain.Screen.newLine();

        Brain.Screen.print("a3: %lf", getAngle(POD_RIGHT, VexLib::deg));
        Brain.Screen.newLine();
        
        Pose2D p = {c.Axis3.position() / 100.0, c.Axis4.position() / 100.0, c.Axis1.position() / 100.0};

        updateSwerve(p);
        
        vex::wait(60, vex::msec);
    }
}
