/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/
#include <algorithm>
#include "FSM/State_FixedStand.h"

State_FixedStand::State_FixedStand(CtrlComponents *ctrlComp)
                :FSMState(ctrlComp, FSMStateName::FIXEDSTAND, "fixed stand"){}

void State_FixedStand::enter(){
    for (int i = 0; i < 4; ++i) {
        if (_ctrlComp->ctrlPlatform == CtrlPlatform::GAZEBO) _lowCmd->setSimStanceGain(i);
        else _lowCmd->setRealStanceGain(i);
        _lowCmd->setZeroDq(i);
        _lowCmd->setZeroTau(i);
    }
    for (int i = 0; i < 12; ++i) {
        _lowCmd->motorCmd[i].q = _lowState->motorState[i].q;
        _startPos[i] = _lowState->motorState[i].q;
    }
    _ctrlComp->setAllStance();
}
void State_FixedStand::run(){
    _percent = std::min(1.0f, _percent + 1.0f / _duration);
    for (int i = 0; i < 12; ++i) {
        _lowCmd->motorCmd[i].q = (1.0f - _percent) * _startPos[i] + _percent * _targetPos[i];
    }
}

void State_FixedStand::exit(){
    _percent = 0;
}

FSMStateName State_FixedStand::checkChange(){
    if(_lowState->userCmd==UserCommand::L2_B) return FSMStateName::PASSIVE;
    if(_lowState->userCmd==UserCommand::L2_X) return FSMStateName::FREESTAND;
    if(_lowState->userCmd==UserCommand::START) return FSMStateName::TROTTING;
    if(_lowState->userCmd==UserCommand::L1_X) return FSMStateName::BALANCETEST;
    if(_lowState->userCmd==UserCommand::L1_A) return FSMStateName::SWINGTEST;
    if(_lowState->userCmd==UserCommand::L1_Y) return FSMStateName::STEPTEST;
#ifdef COMPILE_WITH_MOVE_BASE
    if(_lowState->userCmd==UserCommand::L2_Y) return FSMStateName::MOVE_BASE;
#endif
    return FSMStateName::FIXEDSTAND;
}
