#include "outtake/outtake.hpp"

STATES StateSwitcher::getNextState(STATES currentState){
    switch (currentState) {
        case STATES::IDLE:
            return StateSwitcher::isUp ? STATES::SCORE : STATES::GO_TO_SAFETY;
        case STATES::GO_TO_SAFETY:
            return StateSwitcher::isUp ? STATES::MOVE_TO_IDLE : STATES::MOVE_TO_SCORE_LVL;
        case STATES::MOVE_TO_SCORE_LVL:
            StateSwitcher::isUp = true;
            return STATES::IDLE;
        case STATES::MOVE_TO_IDLE:
            StateSwitcher::isUp = false;
            return STATES::IDLE;
        case STATES::SCORE:
            return STATES::GO_TO_SAFETY;
        default:
            return STATES::IDLE;
    }
}

STATES OuttakeState = STATES::IDLE;

void update(bool score, pillar junction, tristate lvl){
    switch (OuttakeState) {
            
    } 
}

