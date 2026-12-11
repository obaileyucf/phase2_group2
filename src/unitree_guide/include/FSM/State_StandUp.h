/**********************************************************************
 Low-level equivalent of the Go1 high-level command mode 6 (stand up).
***********************************************************************/
#ifndef STANDUP_H
#define STANDUP_H

#include "FSM/FSMState.h"
#include "FSM/ReferenceStand.h"

class State_StandUp : public FSMState{
public:
    State_StandUp(CtrlComponents *ctrlComp);
    ~State_StandUp(){}
    void enter();
    void run();
    void exit();
    FSMStateName checkChange();

private:
    ReferenceStand reference_;
    // Standing pose in Unitree motor order (FR, FL, RR, RL) x (hip, thigh, calf).
    float _targetPos[12] = {0.0, 0.67, -1.3, 0.0, 0.67, -1.3,
                            0.0, 0.67, -1.3, 0.0, 0.67, -1.3};
    float _startPos[12];
    float _duration = 3.0;   // seconds
    float _elapsed = 0;      // seconds
};

#endif  // STANDUP_H
