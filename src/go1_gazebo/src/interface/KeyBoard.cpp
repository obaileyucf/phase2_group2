/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/
#include "interface/KeyBoard.h"
#include <algorithm>
#include <poll.h>
#include <unistd.h>

namespace {
bool isKeyRepeat(std::chrono::steady_clock::time_point &previous){
    // Terminal input has repeated characters instead of key-up events.
    const auto now = std::chrono::steady_clock::now();
    const bool repeated = previous != std::chrono::steady_clock::time_point{}
        && now - previous < std::chrono::milliseconds(750);
    previous = now;
    return repeated;
}
}

KeyBoard::KeyBoard(bool gaitSequence) : _gaitSequence(gaitSequence){
    userCmd = UserCommand::NONE;
    userValue.setZero();
    if(tcgetattr(STDIN_FILENO, &_oldSettings) != 0){
        return;
    }
    auto settings = _oldSettings;
    settings.c_lflag &= ~(ICANON | ECHO);
    _terminalReady = tcsetattr(STDIN_FILENO, TCSANOW, &settings) == 0;
}

KeyBoard::~KeyBoard(){
    if(_terminalReady){
        tcsetattr(STDIN_FILENO, TCSANOW, &_oldSettings);
    }
}

UserCommand KeyBoard::checkCmd(){
    switch (_c){
    case '1':
        return UserCommand::L2_B;
    case '2':
        return UserCommand::L2_A;
    case '3':
        return UserCommand::L2_X;
    case '4':
        return UserCommand::START;
#ifdef COMPILE_WITH_MOVE_BASE
    case '5':
        return _gaitSequence ? UserCommand::NONE : UserCommand::L2_Y;
#endif  // COMPILE_WITH_MOVE_BASE
    case '0':
        return UserCommand::L1_X;
    case '9':
        return UserCommand::L1_A;
    case '8':
        return UserCommand::L1_Y;
    case ' ':
        userValue.setZero();
        return UserCommand::NONE;
    default:
        return UserCommand::NONE;
    }
}

void KeyBoard::changeValue(){
    switch (_c){
    case 'w':case 'W':
        userValue.ly = std::min(userValue.ly+sensitivityLeft, 1.0f);
        break;
    case 's':case 'S':
        userValue.ly = std::max(userValue.ly-sensitivityLeft, -1.0f);
        break;
    case 'd':case 'D':
        userValue.lx = std::min(userValue.lx+sensitivityLeft, 1.0f);
        break;
    case 'a':case 'A':
        userValue.lx = std::max(userValue.lx-sensitivityLeft, -1.0f);
        break;

    case 'i':case 'I':
        userValue.ry = std::min(userValue.ry+sensitivityRight, 1.0f);
        break;
    case 'k':case 'K':
        userValue.ry = std::max(userValue.ry-sensitivityRight, -1.0f);
        break;
    case 'l':case 'L':
        userValue.rx = std::min(userValue.rx+sensitivityRight, 1.0f);
        break;
    case 'j':case 'J':
        userValue.rx = std::max(userValue.rx-sensitivityRight, -1.0f);
        break;
    default:
        break;
    }
}

void KeyBoard::update(){
    // Sequence commands are edge events. The other keys retain their existing behavior.
    if(userCmd == UserCommand::GAIT_ADVANCE || userCmd == UserCommand::GAIT_STOP){
        userCmd = UserCommand::NONE;
    }
    pollfd input{STDIN_FILENO, POLLIN, 0};
    if(!_terminalReady || poll(&input, 1, 0) <= 0 || !(input.revents & POLLIN)
            || read(STDIN_FILENO, &_c, 1) != 1){
        return;
    }
    if(_gaitSequence && (_c == 'w' || _c == 'W')){
        userCmd = isKeyRepeat(_lastForwardKey) ? UserCommand::NONE : UserCommand::GAIT_ADVANCE;
        return;
    }
    if(_gaitSequence && _c == ' '){
        userValue.setZero();
        userCmd = isKeyRepeat(_lastSpaceKey) ? UserCommand::NONE : UserCommand::GAIT_STOP;
        return;
    }
    userCmd = checkCmd();
    if(userCmd == UserCommand::NONE){
        changeValue();
    }
}
