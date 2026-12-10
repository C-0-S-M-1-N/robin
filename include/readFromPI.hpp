#ifndef readFromPIhpp
#define readFromPIhpp
#include "VexLib/Units.hpp"
#include "vex.h"
#include "vex_thread.h"

#define POD_LEFT 1
#define POD_BACK 2
#define POD_RIGHT 3

#define LATCH_LEFT 1
#define LATCH_RIGHT 2
#define STORAGE 3

struct packet {
    vex::color colors[3];
    float angles[3]; // angle in radians
};

void readData();
vex::color getColor(int id);
double getAngle(int id, VexLib::AngleUnits = VexLib::rad);

extern packet DataFromPI;
extern vex::mutex readMux;

#endif
