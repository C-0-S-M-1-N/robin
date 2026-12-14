#include "debug.hpp"
#include "Inits.hpp"
#include "VexLib/Localizer.hpp"
#include "VexLib/Units.hpp"
#include "readFromPI.hpp"

void debugSwerveData(vex::brain &Brain){
    Brain.Screen.clearLine();
    Brain.Screen.print("a1: %lf", getAngle(POD_BACK, VexLib::deg));
    Brain.Screen.newLine();

    Brain.Screen.clearLine();
    Brain.Screen.print("a2: %lf", getAngle(POD_LEFT, VexLib::deg));
    Brain.Screen.newLine();

    Brain.Screen.clearLine();
    Brain.Screen.print("a3: %lf", getAngle(POD_RIGHT, VexLib::deg));
    Brain.Screen.newLine();
}

void debugLocalizerData(vex::brain &Brain){
    VexLib::Pose2D pose = localizer->getEstimatedPose();
    Brain.Screen.clearLine();
    Brain.Screen.print("x: %.2f mm", pose.getX(VexLib::mm));
    Brain.Screen.newLine();

    Brain.Screen.clearLine();
    Brain.Screen.print("y: %.2f mm", pose.getY(VexLib::mm));
    Brain.Screen.newLine();

    Brain.Screen.clearLine();
    Brain.Screen.print("h: %.2f deg", pose.getH(VexLib::deg));
    Brain.Screen.newLine();
}
