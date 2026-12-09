#include "USB.h"
#include "vex.h"

vex::brain Brain;

int main(){
    std::string x;
    while(1){
        std::getline(uin, x);
        uout << 'Q' << std::endl;
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.clearLine();
        Brain.Screen.print("stream data %s", x.c_str());

        vex::wait(60, vex::msec);
    }
}
