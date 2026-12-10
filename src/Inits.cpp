#include "Inits.hpp"
#include "VexLib/Localizer.hpp"
#include "VexLib/TwoWheelLocalizer.hpp"
#include "vex_global.h"
#include "vex_imu.h"
#include "vex_rotation.h"
#include "VexLib/Units.hpp"

using VexLib::Pose2D;

void initSwerve(){
    pod[0] = new DiffyPod(vex::PORT1, vex::PORT2, false);
    pod[1] = new DiffyPod(vex::PORT3, vex::PORT4, false);
    pod[2] = new DiffyPod(vex::PORT5, vex::PORT6, false);
    kinematics = new VexLib::Swerve(
        {Pose2D(1, 0), Pose2D(-1/2.0, sqrt(3) / 2), Pose2D(-1/2, -sqrt(3) / 2)},
        {
            [](Pose2D p){ pod[0]->setVect(p); },
            [](Pose2D p){ pod[1]->setVect(p); },
            [](Pose2D p){ pod[2]->setVect(p); }
        }
    );
}

vex::rotation parallel(vex::PORT10, false), 
              perpendicular(vex::PORT11, false);
vex::inertial imu(vex::PORT20);

void initLocalizer(){
    parallel.resetPosition();
    perpendicular.resetPosition();
    imu.resetHeading();
    localizer = new VexLib::TwoWheelLocalizer(
        Pose2D(0, 0),
        Pose2D(0, 0),
        [](VexLib::AngleUnits a){ return VexLib::convertAngles(VexLib::deg, a, imu.heading(vex::deg)); },
        [](VexLib::DistanceUnits d){
            static double lastRead = 0;
            double read = parallel.position(vex::deg);
            double dr = read - lastRead;
            lastRead = read;

            double dx = dr * M_PI * ODO_WHEEL_DIAMETER_MM;
            return VexLib::convertDistance(VexLib::mm, d, dx);
        },
        [](VexLib::DistanceUnits d){
            static double lastRead = 0;
            double read = perpendicular.position(vex::deg);
            double dr = read - lastRead;
            lastRead = read;

            double dy = dr * M_PI * ODO_WHEEL_DIAMETER_MM;
            return VexLib::convertDistance(VexLib::mm, d, dy);
        }
    );
}

