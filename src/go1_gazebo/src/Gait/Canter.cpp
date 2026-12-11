
#include "Gait/GaitProfile.h"

GaitProfile canterProfile()
{
    GaitProfile profile;

    // Slightly quicker cycle with more overlap in stance for support.
    profile.period = 0.63;
    profile.dutyFactor = 0.60;

    // Three-beat sequence:
    // Mirrored lead: RR -> (RL + FR) -> FL.
    //
    // Ordering: [FR, FL, RR, RL].
    profile.touchdown << 0.24, 0.12, 0.0, 0.12;

    profile.swingHeight = 0.065;
    profile.stateName = "cantering";

    profile.longitudinalAccelerationLimit = 0.25;
    profile.backwardSpeedLimit = 0.15;

    return profile;
}
