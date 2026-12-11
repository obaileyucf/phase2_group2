#include "interface/IOSDKDirect.h"

#include <algorithm>
#include <cstring>
#include <iostream>

#include "message/unitree_joystick.h"

using namespace std::chrono_literals;

IOSDKDirect::IOSDKDirect()
    : udp_(UNITREE_LEGGED_SDK::LOWLEVEL, 8090, "192.168.123.10", 8007) {
    udp_.InitCmdData(sdkCmd_);
    lastFeedback_ = std::chrono::steady_clock::now();
    remotePanel_ = new DirectCmdPanel();
    cmdPanel = remotePanel_;
    std::cout << "The control interface for real robot" << std::endl;
}

void IOSDKDirect::pollFeedback() {
    // The working SDK controller transmits before it waits for state. This
    // first passive frame also lets the robot learn/reply to the UDP endpoint.
    if (!ready()) sendPassiveHeartbeat();
    const auto previousCount = udp_.udpState.RecvCount;
    udp_.Recv();
    if (udp_.udpState.RecvCount == previousCount) return;

    udp_.GetRecv(sdkState_);
    lastFeedback_ = std::chrono::steady_clock::now();
    haveFeedback_ = true;
    if (!reportedReady_) {
        reportedReady_ = true;
        std::cout << "Go1 feedback received. Remote L2+A requests fixed stand." << std::endl;
    }

    for (int i = 0; i < 12; ++i) {
        auto &out = state_.motorState[i];
        const auto &in = sdkState_.motorState[i];
        out.mode = in.mode;
        out.q = in.q;
        out.dq = in.dq;
        out.ddq = in.ddq;
        out.tauEst = in.tauEst;
    }
    for (int i = 0; i < 4; ++i) state_.imu.quaternion[i] = sdkState_.imu.quaternion[i];
    for (int i = 0; i < 3; ++i) {
        state_.imu.gyroscope[i] = sdkState_.imu.gyroscope[i];
        state_.imu.accelerometer[i] = sdkState_.imu.accelerometer[i];
    }

    xRockerBtnDataStruct remote{};
    std::memcpy(&remote, sdkState_.wirelessRemote.data(), sizeof(remote));
    const auto &buttons = remote.btn.components;
    UserCommand command = UserCommand::NONE;
    if (buttons.L2 && buttons.A) command = UserCommand::L2_A;
    else if (buttons.L2 && buttons.B) command = UserCommand::L2_B;
    else if (buttons.L2 && buttons.X) command = UserCommand::L2_X;
    else if (buttons.L1 && buttons.X) command = UserCommand::L1_X;
    else if (buttons.L1 && buttons.A) command = UserCommand::L1_A;
    else if (buttons.L1 && buttons.Y) command = UserCommand::L1_Y;
    else if (buttons.start) command = UserCommand::START;
    remotePanel_->setCommand(command);
    state_.userCmd = command;
    state_.userValue.lx = remote.lx;
    state_.userValue.ly = remote.ly;
    state_.userValue.rx = remote.rx;
    state_.userValue.ry = remote.ry;
    state_.userValue.L2 = remote.L2;
}

bool IOSDKDirect::ready() const {
    return haveFeedback_ && std::chrono::steady_clock::now() - lastFeedback_ < 100ms;
}

void IOSDKDirect::send(const LowlevelCmd &cmd) {
    for (int i = 0; i < 12; ++i) {
        const auto &in = cmd.motorCmd[i];
        auto &out = sdkCmd_.motorCmd[i];
        out.mode = in.mode;
        out.q = in.q;
        out.dq = in.dq;
        out.Kp = in.Kp;
        out.Kd = in.Kd;
        out.tau = in.tau;
    }
    udp_.SetSend(sdkCmd_);
    udp_.Send();
}

void IOSDKDirect::sendPassiveHeartbeat() {
    LowlevelCmd passive{};
    for (auto &motor : passive.motorCmd) {
        motor.mode = 10;
        motor.q = UNITREE_LEGGED_SDK::PosStopF;
        motor.dq = UNITREE_LEGGED_SDK::VelStopF;
        motor.Kp = 0;
        motor.Kd = 3;
        motor.tau = 0;
    }
    send(passive);
}

void IOSDKDirect::sendRecv(const LowlevelCmd *cmd, LowlevelState *state) {
    if (!ready()) {
        sendPassiveHeartbeat();
        remotePanel_->setCommand(UserCommand::L2_B);
        state->userCmd = UserCommand::L2_B;
        state->userValue.setZero();
        return;
    }
    send(*cmd);
    *state = state_;
    state->userCmd = remotePanel_->getUserCmd();
}
