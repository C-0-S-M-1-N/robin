#ifndef Inits_hpp
#define Inits_hpp

#include "SwerveImpl.hpp"
#include "VexLib/Localizer.hpp"
#include "VexLib/SwerveKinematics.hpp"

#define ODO_WHEEL_DIAMETER_MM 32

extern VexLib::Swerve* kinematics;
extern DiffyPod* pod[3];
extern VexLib::Localizer *localizer;
void initSwerve();
void initLocalizer();

#endif
