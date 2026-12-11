/**********************************************************************
 Low-level equivalent of the Go1 high-level command mode 5 (stand down).
***********************************************************************/
#ifndef STANDDOWN_H
#define STANDDOWN_H

#include "FSM/FSMState.h"

class State_StandDown : public FSMState{
public:
    State_StandDown(CtrlComponents *ctrlComp);
    ~State_StandDown(){}
    void enter();
    void run();
    void exit();
    FSMStateName checkChange();

private:
    // Lying/sitting pose in Unitree motor order (FR, FL, RR, RL) x (hip, thigh, calf).
    // Within the URDF limits (thigh -0.686..4.501, calf -2.818..-0.888).
    float _targetPos[12] = {0.0, 1.36, -2.65, 0.0, 1.36, -2.65,
                            0.0, 1.36, -2.65, 0.0, 1.36, -2.65};
    float _startPos[12];
    float _duration = 3.0;   // seconds
    float _elapsed = 0;      // seconds
};

#endif  // STANDDOWN_H
