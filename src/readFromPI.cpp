#include "readFromPI.hpp"
#include "USB.h"
#include "VexLib/Units.hpp"
#include "vex_color.h"
#include "vex_thread.h"
#include <algorithm>
#include <cmath>
#include <string>
#include <inttypes.h>

#define STEPS 4096
#define MIN_LIGHT 50

packet DataFromPI;
vex::mutex readMux;

void set(char c, uint16_t *color, uint16_t col){
    switch (c) {
        case 'r':
            color[0] = col;
        break;
        case 'g':
            color[1] = col;
        break;
        case 'b':
            color[2] = col;
        break;
        case 'c':
            color[3] = col;
        break;
        }
}

void readData(){
    uint16_t x;
    //uint16_t color[4], col;
    //char c;
    while(1){
        uout << "ACK" << std::endl; // send ACK command so the PI gives us a new line
        for(int i = 0; i < 3; i ++){
            uin >> x;
            readMux.lock();
            DataFromPI.angles[i] = x * 2.0f * (float)M_PI / STEPS;
            DataFromPI.angles[i] -= M_PI;
            //DataFromPI.angles[i] = x;
            readMux.unlock();
        }
        uin.ignore(1024, '\n');
        // skip this we dont have the sensors
        /*
        for(int i = 0; i < 3; i ++){
            for(int j = 0; j < 4; j ++){
                uin >> c;
                set(c, color, col); 
            }
            if(color[3] <= MIN_LIGHT){
                readMux.lock();
                DataFromPI.colors[i] = vex::color::transparent;
                readMux.unlock();
                continue;
            }
            
            col = std::max({color[0], color[1], color[2]});

            readMux.lock();
            DataFromPI.colors[i] = vex::color(color[0] / col, color[1] / col, color[2] / col);
            readMux.unlock();
        }
            */

    }
}

vex::color getColor(int id){
    readMux.lock();
    vex::color ret = DataFromPI.colors[id];
    readMux.unlock();
    return ret;
}

double getAngle(int id, VexLib::AngleUnits a){
    readMux.lock();
    double ret =  VexLib::convertAngles(VexLib::rad, a, DataFromPI.angles[id]);
    readMux.unlock();
    return ret;

}
