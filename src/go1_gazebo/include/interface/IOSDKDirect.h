#ifndef GO1_GAZEBO_IOSDK_DIRECT_H
#define GO1_GAZEBO_IOSDK_DIRECT_H

#include <chrono>
#include "interface/IOInterface.h"
#include "unitree_legged_sdk/unitree_legged_sdk.h"

class DirectCmdPanel final : public CmdPanel {
public:
    DirectCmdPanel() { userCmd = UserCommand::NONE; }
    void setCommand(UserCommand command) { userCmd = command; }
};

// Direct Unitree low-level SDK transport. Gait generation remains in
// unitree_guide and uses the selected GaitProfile.
class IOSDKDirect final : public IOInterface {
public:
    IOSDKDirect();
    void pollFeedback();
    bool ready() const;
    void sendPassiveHeartbeat();
    void sendRecv(const LowlevelCmd *cmd, LowlevelState *state) override;

private:
    void send(const LowlevelCmd &cmd);
    UNITREE_LEGGED_SDK::UDP udp_;
    UNITREE_LEGGED_SDK::LowCmd sdkCmd_{};
    UNITREE_LEGGED_SDK::LowState sdkState_{};
    LowlevelState state_{};
    DirectCmdPanel *remotePanel_{nullptr};
    std::chrono::steady_clock::time_point lastFeedback_{};
    bool haveFeedback_{false};
    bool reportedReady_{false};
};

#endif
