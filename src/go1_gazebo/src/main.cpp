
/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
**********************************************************************/

#include <chrono>
#include <memory>
#include <string>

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

    auto node = std::make_shared<rclcpp::Node>(
        "unitree_gazebo_servo",
        rclcpp::NodeOptions()
    );

    rcl_interfaces::msg::ParameterDescriptor gaitParameter;
    gaitParameter.description =
        "Available gaits: walk, trot, canter, gallop, gallop_rotary.";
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

    GaitProfile profile{};

    if (gait == "walk")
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
            "Unknown gait '%s'. Choose walk, trot, canter, gallop, or gallop_rotary.",
            gait.c_str()
        );

        rclcpp::shutdown();
        return 2;
    }

    // Use wall time on hardware unless explicitly overridden. Gazebo continues
    // to use /clock by default.
    const auto &overrides = node->get_node_parameters_interface()->get_parameter_overrides();
    if (overrides.find("use_sim_time") == overrides.end()) {
        node->set_parameter(rclcpp::Parameter("use_sim_time", platform != "real"));
    }
    auto *ioInter = new IOROS(node);

    CtrlComponents ctrlComp(ioInter, node, profile);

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

    RCLCPP_INFO(
        node->get_logger(),
        "Gait: %s | 2: stand | 4: start gait | W/S: forward/back | Space: stop | 1: passive",
        profile.stateName
    );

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
                if (platform == "gazebo") ioInter->sendZeroCommand();
                RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 2000,
                    "Waiting for fresh joint and IMU feedback; keyboard state transitions are paused.");
            }
        }
    );

    rclcpp::spin(node);

    rclcpp::shutdown();

    return 0;
}
