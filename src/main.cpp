#include "SwerveImpl.hpp"
#include "USB.h"
#include "VexLib/Localizer.hpp"
#include "VexLib/SwerveKinematics.hpp"
#include "VexLib/Units.hpp"
#include "VexLib/VexLib.hpp"
#include "readFromPI.hpp"
#include "vex.h"
#include "vex_thread.h"
#include "Inits.hpp"
#include "vex_units.h"
using VexLib::Pose2D;

vex::brain Brain;

double lastTime = 0;

double getElapsedTime(VexLib::TimeUnits t){
    double time = Brain.Timer.systemHighResolution();
    double ret = time - lastTime;
    lastTime = time;

    return VexLib::convertTime(VexLib::us, t, ret);
}

// dont worry about freeing this, the program will terminate early so this will be destroyed
// by the kernel
VexLib::Swerve* kinematics;
DiffyPod* pod[3];
VexLib::Localizer* localizer;
float VOLTAGE;

void updateSwerve(const Pose2D& dir){
    pod[0]->setAngle(VexLib::rad, getAngle(POD_BACK));
    pod[1]->setAngle(VexLib::rad, getAngle(POD_LEFT));
    pod[2]->setAngle(VexLib::rad, getAngle(POD_RIGHT));
    
    kinematics->drive(dir);
}

int main(){
    VOLTAGE = Brain.Battery.voltage(vex::volt);
    initLocalizer();
    initSwerve();
    vex::thread t = vex::thread(readData);

    while(1){
        
    }
}
