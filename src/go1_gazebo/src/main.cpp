
/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
**********************************************************************/

#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

#include "Gait/GaitProfile.h"
#include "control/ControlFrame.h"
#include "interface/IOROS.h"

int main(int argc, char **argv)
{
    using namespace std::chrono_literals;

    rclcpp::init(argc, argv);

    auto node = std::make_shared<rclcpp::Node>("unitree_gazebo_servo");

    rcl_interfaces::msg::ParameterDescriptor gaitParameter;
    gaitParameter.description =
        "Available gaits: walk, trot, canter, gallop, gallop_rotary, sequence (Gazebo).";
    gaitParameter.read_only = true;

    const auto gait = node->declare_parameter<std::string>(
        "gait", "trot", gaitParameter
    );

    rcl_interfaces::msg::ParameterDescriptor platformParameter;
    platformParameter.description = "Control gains: gazebo or real.";
    platformParameter.read_only = true;
    const auto platform = node->declare_parameter<std::string>(
        "platform", "gazebo", platformParameter
    );
    if (platform != "gazebo" && platform != "real")
    {
        RCLCPP_ERROR(node->get_logger(), "Unknown platform '%s'. Choose gazebo or real.", platform.c_str());
        rclcpp::shutdown();
        return 2;
    }

    const bool sequenceMode = gait == "sequence";
    std::optional<GaitSequence> sequence;
    if (sequenceMode)
    {
        if (platform != "gazebo")
        {
            RCLCPP_ERROR(node->get_logger(), "The gait sequence is for Gazebo.");
            rclcpp::shutdown();
            return 2;
        }

        rcl_interfaces::msg::ParameterDescriptor speedParameter;
        speedParameter.read_only = true;
        const auto targets = node->declare_parameter<std::vector<double>>(
            "sequence_targets", {0.24, 0.50, 0.62, 1.00}, speedParameter);
        const auto entries = node->declare_parameter<std::vector<double>>(
            "sequence_entries", {0.18, 0.40, 0.45}, speedParameter);
        bool valid = targets.size() == 4 && entries.size() == 3;
        for (std::size_t i = 0; valid && i < targets.size(); ++i)
        {
            valid = std::isfinite(targets[i]) && targets[i] > 0.03;
            if (valid && i > 0)
            {
                valid = targets[i] > targets[i - 1] && std::isfinite(entries[i - 1])
                    && entries[i - 1] > (i > 1 ? entries[i - 2] : 0.03)
                    && entries[i - 1] < targets[i - 1];
            }
        }
        if (!valid)
        {
            RCLCPP_ERROR(node->get_logger(),
                "Use four increasing sequence_targets and three increasing sequence_entries "
                "in m/s, each below the preceding gait's target.");
            rclcpp::shutdown();
            return 2;
        }

        auto trot = trotProfile();
        trot.longitudinalAccelerationLimit = 0.30;
        sequence = GaitSequence{{
            {walkProfile(), targets[0], 0.0},
            {trot, targets[1], entries[0]},
            {canterProfile(), targets[2], entries[1]},
            {gallopProfile(), targets[3], entries[2]},
        }};
    }

    GaitProfile profile{};

    if (sequence)
    {
        profile = sequence->front().profile;
    }
    else if (gait == "walk")
    {
        profile = walkProfile();
    }
    else if (gait == "trot")
    {
        profile = trotProfile();
    }
    else if (gait == "canter")
    {
        profile = canterProfile();
    }
    else if (gait == "gallop" || gait == "gallop_transverse")
    {
        profile = gallopProfile();
    }
    else if (gait == "gallop_rotary")
    {
        profile = gallopRotaryProfile();
    }
    else
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Unknown gait '%s'. Choose walk, trot, canter, gallop, gallop_rotary, or sequence.",
            gait.c_str()
        );

        rclcpp::shutdown();
        return 2;
    }

    // Gazebo uses /clock by default. A real robot uses wall time.
    const auto &overrides = node->get_node_parameters_interface()->get_parameter_overrides();
    if (overrides.find("use_sim_time") == overrides.end())
    {
        node->set_parameter(rclcpp::Parameter("use_sim_time", platform == "gazebo"));
    }

    auto *ioInter = new IOROS(node, sequenceMode);

    CtrlComponents ctrlComp(ioInter, node, profile);
    ctrlComp.gaitSequence = sequence;

    ctrlComp.ctrlPlatform = platform == "real" ? CtrlPlatform::REALROBOT : CtrlPlatform::GAZEBO;

    constexpr auto controlPeriod = 2ms;
    ctrlComp.dt =
        std::chrono::duration<double>(controlPeriod).count();

    ctrlComp.robotModel = new Go1Robot();

    ctrlComp.waveGen = new WaveGenerator(
        profile.period,
        profile.dutyFactor,
        profile.touchdown
    );

    ctrlComp.geneObj();

    ControlFrame ctrlFrame(&ctrlComp);

    if (sequenceMode)
    {
        RCLCPP_INFO(node->get_logger(),
            "Sequence: 2 stand, 4 arm, W walks or upshifts. Space brakes, then Space at standing enters passive.");
    }
    else
    {
        RCLCPP_INFO(node->get_logger(),
            "Gait: %s | 2: stand | 4: start gait | W/S: forward/back | Space: stop | 1: passive",
            profile.stateName);
    }

    const auto timer = rclcpp::create_timer(
        node,
        node->get_clock(),
        controlPeriod,
        [&]()
        {
            const auto now = node->now();

            if (ioInter->ready(now))
            {
                ctrlFrame.run(now.seconds());
            }
            else
            {
                if (platform == "gazebo")
                {
                    ioInter->sendZeroCommand();
                }
                RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 2000,
                    "Waiting for fresh joint and IMU feedback; keyboard state transitions are paused.");
            }
        }
    );

    rclcpp::spin(node);

    rclcpp::shutdown();

    return 0;
}
