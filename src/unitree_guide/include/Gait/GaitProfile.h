
#ifndef GAITPROFILE_H
#define GAITPROFILE_H

#include "common/mathTypes.h"
#include <array>

struct GaitProfile {
    double period;
    double dutyFactor;

    // Leg order: FR, FL, RR, RL
    Vec4 touchdown;

    float swingHeight;
    const char *stateName;

    double backwardSpeedLimit = 0.0;
    double longitudinalAccelerationLimit = 0.0;
};

struct GaitStage {
    GaitProfile profile;
    double targetSpeed;
    double entrySpeed;
};

using GaitSequence = std::array<GaitStage, 4>;

GaitProfile walkProfile();
GaitProfile trotProfile();
GaitProfile canterProfile();
GaitProfile gallopProfile();
GaitProfile gallopRotaryProfile();

#endif
