/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/
#include <iostream>
#include <unistd.h>
#include <cstring>
#include <sched.h>
#include <cstdlib>
#include <string>
#include <chrono>
#include <iomanip>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "control/ControlFrame.h"
#include "control/CtrlComponents.h"
#include "Gait/WaveGenerator.h"
#include "control/BalanceCtrl.h"

bool running = true;

#ifdef COMPILE_WITH_REAL_ROBOT
#include "interface/IOSDK.h"
#endif // COMPILE_WITH_REAL_ROBOT

#if defined(COMPILE_WITH_REAL_ROBOT) && defined(ROBOT_TYPE_Go1)
int runGo1FootForceDiagnostic(const char *path);
#endif

void setProcessScheduler()
{
    pid_t pid = getpid();
    sched_param param;
    param.sched_priority = sched_get_priority_max(SCHED_FIFO);
    if (sched_setscheduler(pid, SCHED_FIFO, &param) == -1)
    {
        std::cout << "[ERROR] Function setProcessScheduler failed." << std::endl;
    }
}

int main(int argc, char **argv)
{
    if (argc > 1 && std::strcmp(argv[1], "--passive-foot-forces") == 0) {
#if defined(COMPILE_WITH_REAL_ROBOT) && defined(ROBOT_TYPE_Go1)
        if (argc == 3) return runGo1FootForceDiagnostic(argv[2]);
        std::cerr << "Usage: junior_ctrl --passive-foot-forces OUTPUT.csv\n";
#else
        std::cerr << "The foot force diagnostic requires the Go1 hardware build.\n";
#endif
        return 2;
    }

    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("unitree_go1_controller");
    const char *gaitSetting = std::getenv("GO1_GAIT");
    const std::string defaultGait = gaitSetting ? gaitSetting : "trot";
    node->declare_parameter<std::string>("gait", defaultGait);
    const std::string gait = node->get_parameter("gait").as_string();
    if (gait != "walk" && gait != "trot" && gait != "canter") {
        RCLCPP_ERROR(node->get_logger(), "gait must be walk, trot or canter.");
        rclcpp::shutdown();
        return 1;
    }

    /* set real-time process */
    setProcessScheduler();
    /* set the print format */
    std::cout << std::fixed << std::setprecision(3);

    IOInterface *ioInter;
    CtrlPlatform ctrlPlat;

#ifdef COMPILE_WITH_SIMULATION
    ioInter = new IOROS();
    ctrlPlat = CtrlPlatform::GAZEBO;
#endif // COMPILE_WITH_SIMULATION

#ifdef COMPILE_WITH_REAL_ROBOT
    ioInter = new IOSDK(gait == "canter");
    ctrlPlat = CtrlPlatform::REALROBOT;
#endif // COMPILE_WITH_REAL_ROBOT

    CtrlComponents *ctrlComp = new CtrlComponents(ioInter);
    ctrlComp->ctrlPlatform = ctrlPlat;
    ctrlComp->dt = 0.002; // run at 500hz
    ctrlComp->running = &running;

#ifdef ROBOT_TYPE_A1
    ctrlComp->robotModel = new A1Robot();
#endif
#ifdef ROBOT_TYPE_Go1
    ctrlComp->robotModel = new Go1Robot();
#endif

    if (gait == "walk") {
        // Four-beat walk; requires hardware validation.
        ctrlComp->waveGen = new WaveGenerator(1.1, 0.75, Vec4(0, 0.25, 0.5, 0.75));
    } else {
        ctrlComp->waveGen = new WaveGenerator(0.45, 0.5, Vec4(0, 0.5, 0.5, 0));
    }
    std::cout << "Selected gait: " << gait << std::endl;
    // ctrlComp->waveGen = new WaveGenerator(0.4, 0.6, Vec4(0, 0.5, 0.5, 0));  //Walking Trot, only for sim
    // ctrlComp->waveGen = new WaveGenerator(0.4, 0.35, Vec4(0, 0.5, 0.5, 0));  //Running Trot, only for sim
    // ctrlComp->waveGen = new WaveGenerator(0.4, 0.7, Vec4(0, 0, 0, 0));  //Pronk, only for sim

    ctrlComp->geneObj();

    ControlFrame ctrlFrame(ctrlComp);

    auto statusPublisher = node->create_publisher<std_msgs::msg::String>(
        "~/status", rclcpp::QoS(1));
    auto lastStatus = std::chrono::steady_clock::now();

    while (rclcpp::ok() && running)
    {
        ctrlFrame.run();
        const auto now = std::chrono::steady_clock::now();
        if (now - lastStatus >= std::chrono::seconds(1)) {
            std_msgs::msg::String status;
            status.data = "running; gait=" + gait + "; platform=go1_sdk";
            statusPublisher->publish(status);
            lastStatus = now;
        }
    }

    delete ctrlComp;
    if (rclcpp::ok()) rclcpp::shutdown();
    return 0;
}
