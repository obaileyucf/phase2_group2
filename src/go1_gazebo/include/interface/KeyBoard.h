/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/
#ifndef KEYBOARD_H
#define KEYBOARD_H

#include <chrono>
#include <termios.h>
#include "interface/CmdPanel.h"

class KeyBoard : public CmdPanel{
public:
    explicit KeyBoard(bool gaitSequence = false);
    ~KeyBoard() override;
    void update();

private:
    UserCommand checkCmd();
    void changeValue();

    float sensitivityLeft = 0.05;
    float sensitivityRight = 0.05;
    struct termios _oldSettings{};
    bool _terminalReady = false;
    bool _gaitSequence;
    std::chrono::steady_clock::time_point _lastForwardKey{};
    std::chrono::steady_clock::time_point _lastSpaceKey{};
    char _c = '\0';
};

#endif  // KEYBOARD_H
