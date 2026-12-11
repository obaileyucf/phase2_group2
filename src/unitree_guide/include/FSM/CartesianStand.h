#pragma once
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include "FSM/FSMState.h"

// Shared by keys 2 and 6. Fault remains latched until Junior Ctrl restarts.
class CartesianStand {
    using Clock = std::chrono::steady_clock;
    Clock::time_point start, last, report, stalled;
    Vec34 from, to;
    Vec12 target, previous;
    double progress=0, best=1e9;
    bool done=false;
    static bool& fault(){ static bool value=false; return value; }
    static bool valid(int j, double q){
        const double lo[]={-0.863,-0.686,-2.818};
        const double hi[]={0.863,4.501,-0.888};
        return std::isfinite(q) && q>=lo[j%3] && q<=hi[j%3];
    }
    void zero(LowlevelCmd* c){
        for(int i=0;i<4;++i){ c->setZeroGain(i); c->setZeroDq(i); c->setZeroTau(i); }
        for(int j=0;j<12;++j) c->motorCmd[j].q=0;
    }
    void abort(LowlevelCmd* c,const char* reason){
        if(!fault()) std::cerr<<"CARTESIAN STAND ABORT: "<<reason<<"; cutoff, restart required\n";
        fault()=true; done=false; zero(c);
    }
public:
    bool failed() const {return fault();}
    bool complete() const {return done && !fault();}
    void enter(CtrlComponents* ctrl, LowlevelCmd* c, LowlevelState* s){
        if(fault()){zero(c);return;}
        done=false; progress=0; best=1e9; start=last=report=stalled=Clock::now();
        for(int j=0;j<12;++j){
            double q=s->motorState[j].q;
            if(!valid(j,q) || !std::isfinite(s->motorState[j].dq) || std::abs(s->motorState[j].dq)>0.5){abort(c,"invalid initial posture or moving joint");return;}
            previous(j)=q;
        }
        from=ctrl->robotModel->getFeet2BPositions(*s,FrameType::BODY);
        to=ctrl->robotModel->getFeetPosIdeal();
        target=ctrl->robotModel->getQ(to,FrameType::BODY);
        Vec12 initialIK=ctrl->robotModel->getQ(from,FrameType::BODY);
        for(int j=0;j<12;++j){
            if(!valid(j,target(j)) || !std::isfinite(initialIK(j)) || std::abs(initialIK(j)-previous(j))>0.03){abort(c,"IK branch or target invalid");return;}
        }
        for(int i=0;i<4;++i){
            if(ctrl->ctrlPlatform==CtrlPlatform::REALROBOT)c->setRealStanceGain(i);else c->setSimStanceGain(i);
            c->setZeroDq(i);c->setZeroTau(i);
        }
        for(int j=0;j<12;++j)c->motorCmd[j].q=previous(j);
        ctrl->setAllStance();
        std::cout<<"CARTESIAN STAND: shared keys 2/6, target q="<<target.transpose()<<std::endl;
    }
    void run(CtrlComponents* ctrl,LowlevelCmd* c,LowlevelState* s){
        if(fault()){zero(c);return;}
        auto now=Clock::now();
        double dt=std::min(0.02,std::chrono::duration<double>(now-last).count());last=now;
        double err=0, remaining=0;
        for(int j=0;j<12;++j){
            double q=s->motorState[j].q,dq=s->motorState[j].dq;
            if(!valid(j,q)||!std::isfinite(dq)||std::abs(dq)>2.0){abort(c,"joint limit or speed");return;}
            err=std::max(err,std::abs(previous(j)-q));
            remaining=std::max(remaining,std::abs(target(j)-q));
        }
        if(err>0.40){abort(c,"tracking error exceeded 0.40 rad");return;}
        if(remaining<best-0.015){best=remaining;stalled=now;}
        if(!done && std::chrono::duration<double>(now-start).count()>45){abort(c,"timeout");return;}
        if(!done && std::chrono::duration<double>(now-stalled).count()>14){abort(c,"no measurable progress");return;}
        // Pause the common Cartesian path, not individual joints. Keep the
        // existing setpoint so corrective torque can build under the driver cap.
        if(err<0.30 && progress<1){
            double next=std::min(1.0,progress+dt/12.0);
            double a=next*next*(3-2*next);
            Vec34 feet=(1-a)*from+a*to;
            Vec12 q=ctrl->robotModel->getQ(feet,FrameType::BODY);
            bool step=true;
            for(int j=0;j<12;++j){
                if(!valid(j,q(j))){abort(c,"IK joint limit");return;}
                if(std::abs(q(j)-previous(j))>0.025)step=false;
            }
            if(step){previous=q;progress=next;}
        }
        for(int j=0;j<12;++j)c->motorCmd[j].q=previous(j);
        if(progress>=1 && remaining<0.05 && !done){done=true;std::cout<<"CARTESIAN STAND TARGET REACHED (joint position only)\n";}
        if(std::chrono::duration<double>(now-report).count()>=1){
            report=now;std::cout<<"CARTESIAN STAND path="<<progress<<" max_tracking="<<err<<" max_remaining="<<remaining<<std::endl;
        }
    }
};
