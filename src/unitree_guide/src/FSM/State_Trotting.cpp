/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/
#include "FSM/State_Trotting.h"
#include <algorithm>
#include <limits>
#include <iomanip>

State_Trotting::State_Trotting(CtrlComponents *ctrlComp)
             :FSMState(ctrlComp, FSMStateName::TROTTING, ctrlComp->gaitProfile.stateName),
              _est(ctrlComp->estimator), _phase(ctrlComp->phase), 
              _contact(ctrlComp->contact), _robModel(ctrlComp->robotModel), 
              _balCtrl(ctrlComp->balCtrl){
    _gait = new GaitGenerator(ctrlComp);

    _gaitHeight = ctrlComp->gaitProfile.swingHeight;

#ifdef ROBOT_TYPE_Go1
    _Kpp = Vec3(70, 70, 70).asDiagonal();
    _Kdp = Vec3(10, 10, 10).asDiagonal();
    _kpw = 780; 
    _Kdw = Vec3(70, 70, 70).asDiagonal();
    _KpSwing = Vec3(400, 400, 400).asDiagonal();
    _KdSwing = Vec3(10, 10, 10).asDiagonal();
#endif

#ifdef ROBOT_TYPE_A1
    _Kpp = Vec3(20, 20, 100).asDiagonal();
    _Kdp = Vec3(20, 20, 20).asDiagonal();
    _kpw = 400;
    _Kdw = Vec3(50, 50, 50).asDiagonal();
    _KpSwing = Vec3(400, 400, 400).asDiagonal();
    _KdSwing = Vec3(10, 10, 10).asDiagonal();
#endif

    _vxLim = _robModel->getRobVelLimitX();
    _vyLim = _robModel->getRobVelLimitY();
    _wyawLim = _robModel->getRobVelLimitYaw();

}

State_Trotting::~State_Trotting(){
    delete _gait;
}

void State_Trotting::enter(){
    _pcd = _est->getPosition();
    _pcd(2) = -_robModel->getFeetPosIdeal()(2, 0);
    _vCmdBody.setZero();
    _vCmdLongitudinal = 0.0;
    _yawCmd = _lowState->getYaw();
    _dYawCmdPast = 0.0;
    _Rd = rotz(_yawCmd);
    _wCmdGlobal.setZero();

    if(sequenceEnabled()){
        _gaitStage = 0;
        _sequenceMotion = SequenceMotion::Standing;
        _shiftPending = false;
        _filteredForwardSpeed = 0.0;
        const auto &first = _ctrlComp->gaitSequence->front().profile;
        _ctrlComp->waveGen->resetProfile(first);
        _stateNameString = first.stateName;
        _gaitHeight = first.swingHeight;
    }

    _ctrlComp->ioInter->zeroCmdPanel();
    _gait->restart();
}

void State_Trotting::exit(){
    _ctrlComp->ioInter->zeroCmdPanel();
    _ctrlComp->setAllSwing();
}

FSMStateName State_Trotting::checkChange(){
    if(_lowState->userCmd == UserCommand::L2_B
        || _sequenceMotion == SequenceMotion::PassiveRequested){
        return FSMStateName::PASSIVE;
    }
    else if(_lowState->userCmd == UserCommand::L2_A){
        return FSMStateName::FIXEDSTAND;
    }
    else{
        return FSMStateName::TROTTING;
    }
}

void State_Trotting::run(){
    _posBody = _est->getPosition();
    _velBody = _est->getVelocity();
    _posFeet2BGlobal = _est->getPosFeet2BGlobal();
    _posFeetGlobal = _est->getFeetPos();
    _velFeetGlobal = _est->getFeetVel();
    _B2G_RotMat = _lowState->getRotMat();
    _G2B_RotMat = _B2G_RotMat.transpose();
    _yaw = _lowState->getYaw();
    _dYaw = _lowState->getDYaw();

    _userValue = _lowState->userValue;

    getUserCmd();
    if(sequenceEnabled()){
        updateGaitSequence();
    }
    calcCmd();

    _gait->setGait(_vCmdGlobal.segment(0,2), _wCmdGlobal(2), _gaitHeight);
    _gait->run(_posFeetGlobalGoal, _velFeetGlobalGoal);

    calcTau();
    calcQQd();

    const bool settling = sequenceEnabled()
        && (_sequenceMotion == SequenceMotion::Standing
            || _sequenceMotion == SequenceMotion::PassiveRequested
            || (_sequenceMotion == SequenceMotion::Braking && readyToStand()));
    if(!settling && checkStepOrNot()){
        _ctrlComp->setStartWave();
    }else{
        _ctrlComp->setAllStance();
    }

    _lowCmd->setTau(_tau);
    _lowCmd->setQ(vec34ToVec12(_qGoal));
    _lowCmd->setQd(vec34ToVec12(_qdGoal));

    for(int i(0); i<4; ++i){
        if((*_contact)(i) == 0){
            _lowCmd->setSwingGain(i);
        }else{
            _lowCmd->setStableGain(i);
        }
    }

}

bool State_Trotting::sequenceEnabled() const{
    return _stateName == FSMStateName::TROTTING && _ctrlComp->gaitSequence.has_value();
}

bool State_Trotting::readyToStand() const{
    return _gaitStage == 0 && std::abs(_vCmdLongitudinal) < 0.03
        && _velBody.head<2>().norm() < 0.10;
}

void State_Trotting::updateGaitSequence(){
    const auto &stages = *_ctrlComp->gaitSequence;
    const double measured = (_G2B_RotMat * _velBody)(0);
    const double factor = _ctrlComp->dt / (0.10 + _ctrlComp->dt);
    _filteredForwardSpeed += factor * (measured - _filteredForwardSpeed);

    const auto command = _lowState->userCmd;
    if(command == UserCommand::L2_A || command == UserCommand::L2_B){
        _shiftPending = false;
        _vCmdBody(0) = 0.0;
        return;
    }

    if(command == UserCommand::GAIT_STOP){
        _shiftPending = false;
        if(_sequenceMotion == SequenceMotion::Standing){
            _sequenceMotion = SequenceMotion::PassiveRequested;
        }else if(_sequenceMotion == SequenceMotion::Moving){
            _sequenceMotion = SequenceMotion::Braking;
            RCLCPP_INFO(_ctrlComp->node->get_logger(), "Stopping through the slower gaits.");
        }
    }

    if(_sequenceMotion == SequenceMotion::Braking){
        _vCmdBody(0) = brakeGaitSequence();
        if(readyToStand() && _contact->sum() == 4){
            _sequenceMotion = SequenceMotion::Standing;
            RCLCPP_INFO(_ctrlComp->node->get_logger(), "Standing. W starts walking again. Space enters passive mode.");
        }
        return;
    }

    if(command == UserCommand::GAIT_ADVANCE){
        if(_sequenceMotion == SequenceMotion::Standing){
            _sequenceMotion = SequenceMotion::Moving;
            RCLCPP_INFO(_ctrlComp->node->get_logger(),
                "Walking target %.2f m/s.", stages.front().targetSpeed);
        }else if(_sequenceMotion == SequenceMotion::Moving
            && !_shiftPending && _gaitStage + 1 < stages.size()){
            _shiftPending = true;
            const auto &next = stages[_gaitStage + 1];
            RCLCPP_INFO(_ctrlComp->node->get_logger(),
                "Requested %s. Waiting for %.2f m/s and a supported foot phase.",
                next.profile.stateName, next.entrySpeed);
        }
    }

    if(_shiftPending){
        const auto &next = stages[_gaitStage + 1];
        if(_filteredForwardSpeed >= next.entrySpeed && applyGaitShift(_gaitStage + 1, false)){
            _shiftPending = false;
            RCLCPP_INFO(_ctrlComp->node->get_logger(),
                "Shifted to %s at %.2f m/s. Target %.2f m/s.",
                next.profile.stateName, _filteredForwardSpeed, next.targetSpeed);
        }else{
            RCLCPP_INFO_THROTTLE(_ctrlComp->node->get_logger(), *_ctrlComp->node->get_clock(), 1000,
                "Waiting for %s: measured %.2f m/s, entry %.2f m/s, current target %.2f m/s.",
                next.profile.stateName, _filteredForwardSpeed, next.entrySpeed,
                stages[_gaitStage].targetSpeed);
        }
    }

    _vCmdBody(0) = _sequenceMotion == SequenceMotion::Moving
        ? stages[_gaitStage].targetSpeed : 0.0;
}

double State_Trotting::brakeGaitSequence(){
    if(_gaitStage == 0){
        return 0.0;
    }

    const auto &stages = *_ctrlComp->gaitSequence;
    const std::size_t lower = _gaitStage - 1;
    const auto &next = stages[lower];
    // Hold near the slower gait's usual speed if the feet need more time.
    // Keep the ramp continuous and never raise its forward speed during braking.
    constexpr double entryMargin = 0.05;
    const double entry = next.targetSpeed + entryMargin;
    if(std::abs(_filteredForwardSpeed) <= entry && std::abs(_vCmdLongitudinal) <= entry
        && _gait->swingHandoffComplete() && applyGaitShift(lower, true)){
        RCLCPP_INFO(_ctrlComp->node->get_logger(),
            "Downshifted to %s at %.2f m/s.", next.profile.stateName, _filteredForwardSpeed);
    }else{
        RCLCPP_INFO_THROTTLE(_ctrlComp->node->get_logger(), *_ctrlComp->node->get_clock(), 1000,
            "Braking for %s: measured %.2f m/s, downshift at %.2f m/s or less with support.",
            next.profile.stateName, _filteredForwardSpeed, entry);
    }
    return _gaitStage == 0 ? 0.0
        : std::clamp(_vCmdLongitudinal, 0.0, stages[_gaitStage - 1].targetSpeed);
}

bool State_Trotting::applyGaitShift(std::size_t stage, bool braking){
    if(_B2G_RotMat(2, 2) <= 0.94){
        return false;
    }
    // Joint/IMU-based heights are compared with the lowest scheduled support.
    // A foot finishing its swing has a tighter height limit on downshifts.
    double lowest = std::numeric_limits<double>::infinity();
    for(int leg = 0; leg < 4; ++leg){
        if((*_contact)(leg)){
            lowest = std::min(lowest, _posFeetGlobal(2, leg));
        }
    }
    VecInt4 grounded = VecInt4::Zero();
    for(int leg = 0; leg < 4; ++leg){
        const bool supporting = (*_contact)(leg) != 0;
        const double heightTolerance = supporting ? 0.05 : 0.025;
        grounded(leg) = (supporting || braking)
            && _posFeetGlobal(2, leg) <= lowest + heightTolerance;
    }

    const auto &profile = (*_ctrlComp->gaitSequence)[stage].profile;
    const VecInt4 oldContact = *_contact;
    if(!_ctrlComp->waveGen->tryTransition(profile, grounded, *_phase, *_contact, braking)){
        return false;
    }
    _gaitStage = stage;
    _stateNameString = profile.stateName;
    _gaitHeight = profile.swingHeight;
    _gait->retimeSwing((*_contact - oldContact).cwiseMax(0));
    return true;
}

bool State_Trotting::checkStepOrNot(){
    if( (fabs(_vCmdBody(0)) > 0.03) ||
        (fabs(_vCmdLongitudinal) > 0.03) ||
        (fabs(_vCmdBody(1)) > 0.03) ||
        (fabs(_posError(0)) > 0.08) ||
        (fabs(_posError(1)) > 0.08) ||
        (fabs(_velError(0)) > 0.05) ||
        (fabs(_velError(1)) > 0.05) ||
        (fabs(_dYawCmd) > 0.20) ){
        return true;
    }else{
        return false;
    }
}

void State_Trotting::setHighCmd(double vx, double vy, double wz){
    _vCmdBody(0) = vx;
    _vCmdBody(1) = vy;
    _vCmdBody(2) = 0; 
    _dYawCmd = wz;
}

void State_Trotting::getUserCmd(){
    /* Movement */
    _vCmdBody(0) =  invNormalize(_userValue.ly, _vxLim(0), _vxLim(1));
    _vCmdBody(1) = -invNormalize(_userValue.lx, _vyLim(0), _vyLim(1));
    _vCmdBody(2) = 0;

    /* Turning */
    _dYawCmd = -invNormalize(_userValue.rx, _wyawLim(0), _wyawLim(1));
    _dYawCmd = 0.9*_dYawCmdPast + (1-0.9) * _dYawCmd;
    _dYawCmdPast = _dYawCmd;
}

void State_Trotting::calcCmd(){
    /* Movement */
    Vec3 vCmdBody = _vCmdBody;
    const GaitProfile &profile = sequenceEnabled()
        ? (*_ctrlComp->gaitSequence)[_gaitStage].profile
        : _ctrlComp->gaitProfile;
    if(profile.longitudinalAccelerationLimit > 0.0){
        const double target = std::max(vCmdBody(0), -profile.backwardSpeedLimit);
        // Cap commanded deceleration while stepping down through the gaits.
        constexpr double sequenceDeceleration = 0.45;
        const double limit = sequenceEnabled() && _sequenceMotion == SequenceMotion::Braking
            ? sequenceDeceleration : profile.longitudinalAccelerationLimit;
        const double maxChange = limit * _ctrlComp->dt;
        _vCmdLongitudinal += std::clamp(target - _vCmdLongitudinal, -maxChange, maxChange);
        vCmdBody(0) = _vCmdLongitudinal;
    }
    _vCmdGlobal = _B2G_RotMat * vCmdBody;

    _vCmdGlobal(0) = saturation(_vCmdGlobal(0), Vec2(_velBody(0)-0.2, _velBody(0)+0.2));
    _vCmdGlobal(1) = saturation(_vCmdGlobal(1), Vec2(_velBody(1)-0.2, _velBody(1)+0.2));

    _pcd(0) = saturation(_pcd(0) + _vCmdGlobal(0) * _ctrlComp->dt, Vec2(_posBody(0) - 0.05, _posBody(0) + 0.05));
    _pcd(1) = saturation(_pcd(1) + _vCmdGlobal(1) * _ctrlComp->dt, Vec2(_posBody(1) - 0.05, _posBody(1) + 0.05));

    _vCmdGlobal(2) = 0;

    /* Turning */
    _yawCmd = _yawCmd + _dYawCmd * _ctrlComp->dt;

    _Rd = rotz(_yawCmd);
    _wCmdGlobal(2) = _dYawCmd;
}

void State_Trotting::calcTau(){
    _posError = _pcd - _posBody;
    _velError = _vCmdGlobal - _velBody;

    _ddPcd = _Kpp * _posError + _Kdp * _velError;
    _dWbd  = _kpw*rotMatToExp(_Rd*_G2B_RotMat) + _Kdw * (_wCmdGlobal - _lowState->getGyroGlobal());

    _ddPcd(0) = saturation(_ddPcd(0), Vec2(-3, 3));
    _ddPcd(1) = saturation(_ddPcd(1), Vec2(-3, 3));
    _ddPcd(2) = saturation(_ddPcd(2), Vec2(-5, 5));

    _dWbd(0) = saturation(_dWbd(0), Vec2(-40, 40));
    _dWbd(1) = saturation(_dWbd(1), Vec2(-40, 40));
    _dWbd(2) = saturation(_dWbd(2), Vec2(-10, 10));

    _forceFeetGlobal = - _balCtrl->calF(_ddPcd, _dWbd, _B2G_RotMat, _posFeet2BGlobal, *_contact);

    for(int i(0); i<4; ++i){
        if((*_contact)(i) == 0){
            _forceFeetGlobal.col(i) = _KpSwing*(_posFeetGlobalGoal.col(i) - _posFeetGlobal.col(i)) + _KdSwing*(_velFeetGlobalGoal.col(i)-_velFeetGlobal.col(i));
        }
    }

    _forceFeetBody = _G2B_RotMat * _forceFeetGlobal;
    _q = vec34ToVec12(_lowState->getQ());
    _tau = _robModel->getTau(_q, _forceFeetBody);
}

void State_Trotting::calcQQd(){

    Vec34 _posFeet2B;
    _posFeet2B = _robModel->getFeet2BPositions(*_lowState,FrameType::BODY);
    
    for(int i(0); i<4; ++i){
        _posFeet2BGoal.col(i) = _G2B_RotMat * (_posFeetGlobalGoal.col(i) - _posBody);
        _velFeet2BGoal.col(i) = _G2B_RotMat * (_velFeetGlobalGoal.col(i) - _velBody); 
        // _velFeet2BGoal.col(i) = _G2B_RotMat * (_velFeetGlobalGoal.col(i) - _velBody - _B2G_RotMat * (skew(_lowState->getGyro()) * _posFeet2B.col(i)) );  //  c.f formula (6.12) 
    }
    
    _qGoal = vec12ToVec34(_robModel->getQ(_posFeet2BGoal, FrameType::BODY));
    _qdGoal = vec12ToVec34(_robModel->getQd(_posFeet2B, _velFeet2BGoal, FrameType::BODY));
}

