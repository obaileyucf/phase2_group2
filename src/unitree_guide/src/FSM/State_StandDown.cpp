/**********************************************************************
 Low-level equivalent of the Go1 high-level command mode 5.
 Eases every joint from its measured position to a fixed pose under
 stance-gain position control, then holds that pose.
***********************************************************************/
#include <algorithm>
#include <cmath>
#include "FSM/State_StandDown.h"

State_StandDown::State_StandDown(CtrlComponents *ctrlComp)
        :FSMState(ctrlComp, FSMStateName::STANDDOWN, "stand down"){}

void State_StandDown::enter(){
    for(int i=0; i<4; i++){
        if(_ctrlComp->ctrlPlatform == CtrlPlatform::GAZEBO){
            _lowCmd->setSimStanceGain(i);
        }
        else if(_ctrlComp->ctrlPlatform == CtrlPlatform::REALROBOT){
            _lowCmd->setRealStanceGain(i);
        }
        _lowCmd->setZeroDq(i);
        _lowCmd->setZeroTau(i);
    }
    // Start from where the joints actually are so there is no jump.
    for(int j=0; j<12; j++){
        _startPos[j] = _lowState->motorState[j].q;
        _lowCmd->motorCmd[j].q = _startPos[j];
    }
    _elapsed = 0;
    _ctrlComp->setAllStance();
}

void State_StandDown::run(){
    _elapsed = std::min(_elapsed + (float)_ctrlComp->dt, _duration);
    const float x = _elapsed / _duration;
    // Smoothstep (zero velocity at both ends), like the firmware's soft motion.
    const float s = x*x*(3 - 2*x);
    for(int j=0; j<12; j++){
        _lowCmd->motorCmd[j].q = (1 - s)*_startPos[j] + s*_targetPos[j];
    }
}

void State_StandDown::exit(){
    _elapsed = 0;
}

FSMStateName State_StandDown::checkChange(){
    const UserCommand cmd = _lowState->userCmd;
    if(cmd == UserCommand::L2_B){
        return FSMStateName::PASSIVE;
    }
    else if(cmd == UserCommand::STAND_UP){
        return FSMStateName::STANDUP;
    }
    else{
        return FSMStateName::STANDDOWN;
    }
}
