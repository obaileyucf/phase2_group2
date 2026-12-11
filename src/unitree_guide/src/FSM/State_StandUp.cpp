/**********************************************************************
 Low-level equivalent of the Go1 high-level command mode 6.
 Eases every joint from its measured position to a fixed pose under
 stance-gain position control, then holds that pose.
***********************************************************************/
#include <algorithm>
#include <cmath>
#include "FSM/State_StandUp.h"

State_StandUp::State_StandUp(CtrlComponents *ctrlComp)
        :FSMState(ctrlComp, FSMStateName::STANDUP, "stand up"){}

void State_StandUp::enter(){
    reference_.enter(_lowCmd,_lowState,_ctrlComp->ctrlPlatform==CtrlPlatform::REALROBOT);
    _ctrlComp->setAllStance();
}
void State_StandUp::run(){reference_.run(_lowCmd,_lowState);}

void State_StandUp::exit(){
    _elapsed = 0;
}

FSMStateName State_StandUp::checkChange(){
    if(_lowState->userCmd==UserCommand::L2_B) return FSMStateName::PASSIVE;
    // Commissioning build: no gait or stand-down transitions from stand.
    return FSMStateName::STANDUP;
}
