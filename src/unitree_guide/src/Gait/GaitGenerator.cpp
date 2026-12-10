/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/
#include "Gait/GaitGenerator.h"
#include <algorithm>

GaitGenerator::GaitGenerator(CtrlComponents *ctrlComp)
              : _waveG(ctrlComp->waveGen), _est(ctrlComp->estimator), 
                _phase(ctrlComp->phase), _contact(ctrlComp->contact), 
                _robModel(ctrlComp->robotModel), _state(ctrlComp->lowState){
    _feetCal = new FeetEndCal(ctrlComp);
    _firstRun = true;
}

GaitGenerator::~GaitGenerator(){
    delete _feetCal;
}

void GaitGenerator::setGait(Vec2 vxyGoalGlobal, float dYawGoal, float gaitHeight){
    _vxyGoal = vxyGoalGlobal;
    _dYawGoal = dYawGoal;
    _gaitHeight = gaitHeight;
}

void GaitGenerator::restart(){
    _firstRun = true;
    _vxyGoal.setZero();
    _retimeSwing = false;
    _correctionStart.setConstant(-1.0);
}

void GaitGenerator::retimeSwing(const VecInt4 &newSupport){
    _retimeSwing = !_firstRun;
    _newSupport = newSupport;
}

bool GaitGenerator::swingHandoffComplete() const{
    return !_retimeSwing && _correctionStart.maxCoeff() < 0.0;
}

void GaitGenerator::run(Vec34 &feetPos, Vec34 &feetVel){
    if(_firstRun){
        _startP = _est->getFeetPos();
        _firstRun = false;
    }

    for(int i(0); i<4; ++i){
        if((*_contact)(i) == 1){
            _correctionStart(i) = -1.0;
            // Plant a newly supported foot where it touched down, instead of
            // reusing the old reference from before its swing.
            if(_retimeSwing ? _newSupport(i) != 0 : (*_phase)(i) < 0.5){
                _startP.col(i) = _est->getFootPos(i);
            }
            feetPos.col(i) = _startP.col(i);
            feetVel.col(i).setZero();
        }
        else{
            _endP.col(i) = _feetCal->calFootPos(i, _vxyGoal, _dYawGoal, (*_phase)(i));

            feetPos.col(i) = getFootPos(i);
            feetVel.col(i) = getFootVel(i);
            if(_retimeSwing){
                _correctionStart(i) = (*_phase)(i);
                _positionCorrection.col(i) = _pastP.col(i) - feetPos.col(i);
                _velocityCorrection.col(i) = _pastV.col(i) - feetVel.col(i);
            }
            if(_correctionStart(i) >= 0.0){
                correctSwing(i, feetPos, feetVel);
            }
        }
    }
    _retimeSwing = false;
    _pastP = feetPos;
    _pastV = feetVel;
    _phasePast = *_phase;
}

void GaitGenerator::correctSwing(int leg, Vec34 &feetPos, Vec34 &feetVel){
    // A cubic correction matches the old position and velocity at the handoff
    // and reaches zero with zero slope at the next planned touchdown.
    const double start = _correctionStart(leg);
    const double duration = (1.0 - start) * _waveG->getTswing();
    const double t = std::clamp(((*_phase)(leg) - start) / (1.0 - start), 0.0, 1.0);
    const double t2 = t * t;
    const double t3 = t2 * t;
    feetPos.col(leg) += (2.0 * t3 - 3.0 * t2 + 1.0) * _positionCorrection.col(leg)
        + (t3 - 2.0 * t2 + t) * duration * _velocityCorrection.col(leg);
    feetVel.col(leg) += (6.0 * t2 - 6.0 * t) / duration * _positionCorrection.col(leg)
        + (3.0 * t2 - 4.0 * t + 1.0) * _velocityCorrection.col(leg);
}

Vec3 GaitGenerator::getFootPos(int i){
    Vec3 footPos;

    footPos(0) = cycloidXYPosition(_startP.col(i)(0), _endP.col(i)(0), (*_phase)(i));
    footPos(1) = cycloidXYPosition(_startP.col(i)(1), _endP.col(i)(1), (*_phase)(i));
    footPos(2) =  cycloidZPosition(_startP.col(i)(2), _gaitHeight, (*_phase)(i));
    
    return footPos;
}

Vec3 GaitGenerator::getFootVel(int i){
    Vec3 footVel;

    footVel(0) = cycloidXYVelocity(_startP.col(i)(0), _endP.col(i)(0), (*_phase)(i));
    footVel(1) = cycloidXYVelocity(_startP.col(i)(1), _endP.col(i)(1), (*_phase)(i));
    footVel(2) =  cycloidZVelocity(_gaitHeight, (*_phase)(i));

    return footVel;
}

float GaitGenerator::cycloidXYPosition(float start, float end, float phase){
    float phasePI = 2 * M_PI * phase;
    return (end - start)*(phasePI - sin(phasePI))/(2*M_PI) + start;
}

float GaitGenerator::cycloidXYVelocity(float start, float end, float phase){
    float phasePI = 2 * M_PI * phase;
    return (end - start)*(1 - cos(phasePI)) / _waveG->getTswing();
}

float GaitGenerator::cycloidZPosition(float start, float h, float phase){
    float phasePI = 2 * M_PI * phase;
    return h*(1 - cos(phasePI))/2 + start;
}

float GaitGenerator::cycloidZVelocity(float h, float phase){
    float phasePI = 2 * M_PI * phase;
    return h*M_PI * sin(phasePI) / _waveG->getTswing();
}