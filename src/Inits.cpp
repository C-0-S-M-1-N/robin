#include "Inits.hpp"
#include "VexLib/Localizer.hpp"
#include "VexLib/TwoWheelLocalizer.hpp"
#include "vex_global.h"
#include "vex_imu.h"
#include "vex_rotation.h"
#include "VexLib/Units.hpp"

using VexLib::Pose2D;

void initSwerve(){
    pod[0] = new DiffyPod(vex::PORT15, vex::PORT17, false,
                          {.P = 0.4, .I = 0, .D = 0.0003, .F = 0}); // back
    pod[1] = new DiffyPod(vex::PORT16, vex::PORT18, false,
                          {.P = 0.4, .I = 0, .D = 0.0003, .F = 0}); // right
    pod[2] = new DiffyPod(vex::PORT19, vex::PORT20, false,
                          {.P = 0.4, .I = 0, .D = 0.0003, .F = 0}); // left
    kinematics = new VexLib::Swerve(
        {Pose2D(1, 0), Pose2D(-1/2.0, sqrt(3) / 2), Pose2D(-1/2.0, -sqrt(3) / 2)},
        {
            [](Pose2D p){ pod[0]->setVect(p); },
            [](Pose2D p){ pod[1]->setVect(p); },
            [](Pose2D p){ pod[2]->setVect(p); }
        }
    );
}

vex::rotation parallel(vex::PORT6, false), 
              perpendicular(vex::PORT9, false);
vex::inertial imu(vex::PORT21);

void initLocalizer(){
    parallel.resetPosition();
    perpendicular.resetPosition();
    //imu.startCalibration();
    imu.calibrate();
    while(imu.isCalibrating());
    //imu.resetHeading();
    localizer = new VexLib::TwoWheelLocalizer(
        Pose2D(0, 0),
        Pose2D(0, 0),
        [](VexLib::AngleUnits a){ return VexLib::convertAngles(VexLib::deg, a, imu.heading(vex::deg)); },
        [](VexLib::DistanceUnits d){
            static double lastRead = 0;
            double read = parallel.position(vex::deg);
            double dr = read - lastRead;
            while(dr <= -180) dr += 180;
            while(dr >= 180) dr += 180;
            lastRead = read;

            double dx = VexLib::convertAngles(VexLib::deg, VexLib::rad, dr) * M_PI * ODO_WHEEL_DIAMETER_MM;
            return VexLib::convertDistance(VexLib::mm, d, dx);
        },
        [](VexLib::DistanceUnits d){
            static double lastRead = 0;
            double read = perpendicular.position(vex::deg);
            double dr = read - lastRead;
            while(dr <= -180) dr += 180;
            while(dr >= 180) dr += 180;
            lastRead = read;

            double dy = VexLib::convertAngles(VexLib::deg, VexLib::rad, dr) * M_PI * ODO_WHEEL_DIAMETER_MM;
            return VexLib::convertDistance(VexLib::mm, d, dy);
        }
    );
}

