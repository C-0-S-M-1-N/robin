#ifndef outtake_hpp
#define outtake_hpp

#include "outtake/arm.hpp"
#include "outtake/lift.hpp"

enum class tristate{
    UP,
    DOWN,
    NIL
};
enum class pillar{
    LOW,
    MEDIUM,
    HIGH
};

enum class STATES{
    IDLE,
    GO_TO_SAFETY,
    MOVE_TO_IDLE,
    MOVE_TO_SCORE_LVL,
    SCORE
};
extern STATES OuttakeState;

class StateSwitcher {
    // used to see if at IDLE we are up and scoreing
    static bool isUp;
public:
    static STATES getNextState(STATES currentState);
};

inline void initOuttake(){
    initLift();
    initArm();
}

void update(bool score, pillar, tristate);

#endif
