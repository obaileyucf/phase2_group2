#pragma once
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iostream>
#include "message/LowlevelCmd.h"
#include "message/LowlevelState.h"
// Adapted from UnitreeGoGait generate_standup and gaitlib::ik (uploaded reference).
class ReferenceStand {
    using Clock=std::chrono::steady_clock;
    std::array<double,12> start{}, target{};
    Clock::time_point last, lastPrint, entered;
    double phase=0;
    bool real=false, done=false;
    static bool &fault(){static bool value=false; return value;}
    static double smooth(double x){x=std::clamp(x,0.0,1.0);return x*x*(3-2*x);}
    static std::array<double,3> pose(double x,double y){
        constexpr double L=.213;
        double thigh=std::atan(x/y)+std::acos(std::clamp(std::hypot(x,y)/(2*L),0.0,1.0));
        double calf=std::asin(std::clamp(-x/L-std::sin(thigh),-1.0,1.0))-thigh;
        return {0,thigh,calf};
    }
    void stop(LowlevelCmd *cmd){for(auto &m:cmd->motorCmd){m.Kp=0;m.Kd=0;m.tau=0;m.dq=0;}}
public:
    void enter(LowlevelCmd *cmd,LowlevelState *state,bool hardware){
        real=hardware; done=false; phase=0; last=lastPrint=entered=Clock::now();
        for(int i=0;i<12;++i){start[i]=target[i]=state->motorState[i].q;cmd->motorCmd[i].q=start[i];}
        stop(cmd);
        std::cout<<"REFERENCE STAND: V2 direct measured-to-standing"<<std::endl;
    }
    void run(LowlevelCmd *cmd,LowlevelState *state){
        if(fault()){stop(cmd);return;}
        auto now=Clock::now(); double dt=std::clamp(std::chrono::duration<double>(now-last).count(),0.0,.02);last=now;
        double err=0; bool invalid=false;
        for(int i=0;i<12;++i){double q=state->motorState[i].q,dq=state->motorState[i].dq;invalid=invalid||!std::isfinite(q)||!std::isfinite(dq)||(real&&std::abs(dq)>2);err=std::max(err,std::abs(q-target[i]));}
        if(invalid){fault()=true;stop(cmd);std::cerr<<"REFERENCE STAND ABORT: feedback"<<std::endl;return;}
        // Let the robot catch up before advancing the pose. Match the hardware
        // interface's 0.20 rad position-error clamp so it can reach the full
        // commissioning torque cap without letting the reference run away.
        constexpr double maxTrackingError=0.20;
        if(err<maxTrackingError) phase=std::min(9.0,phase+dt);
        if(!done && now-entered>std::chrono::seconds(45)){fault()=true;stop(cmd);std::cerr<<"REFERENCE STAND ABORT: overall timeout; restart required"<<std::endl;return;}
        const auto standing=pose(-.05,-.3408); const double u=smooth(phase/9.0);
        for(int i=0;i<12;++i){
            double desired=start[i]+u*(standing[i%3]-start[i]);
            target[i]+=std::clamp(desired-target[i],-.25*dt,.25*dt);
            auto &m=cmd->motorCmd[i];m.mode=10;m.q=target[i];m.dq=0;m.tau=0;m.Kp=real?45:180;m.Kd=real?3:8;
        }
        if(now-lastPrint>=std::chrono::seconds(1)){
            lastPrint=now;
            std::cout<<"REFERENCE STAND V2 phase="<<phase<<"/9 tracking="<<err<<" progression="<<(err<maxTrackingError?(phase<9.0?"RUNNING":"FINAL_HOLD"):"HELD")<<std::endl;
            for(int i=0;i<12;++i) std::cout<<i<<" q="<<state->motorState[i].q<<" target="<<target[i]<<" tauEst="<<state->motorState[i].tauEst<<std::endl;
        }
        if(phase>=9 && err<.05){auto end=pose(-.05,-.3408);bool reached=true;for(int i=0;i<12;++i)reached=reached&&std::abs(state->motorState[i].q-end[i%3])<.05;if(reached&&!done){done=true;std::cout<<"REFERENCE STAND TARGET REACHED (joint positions only)"<<std::endl;}}
    }
    bool complete()const{return done&&!fault();}
};
