#pragma once
#include <deque>
#include <cmath>
// SI units. 0 moving/unknown, 1 stopping, 2 static, 3 wrist activity, 4 starting
struct StopGate {
    struct Sample{double t,a,w;};
    std::deque<Sample> win;
    double quiet=0,strong=0,lastLow=-100,lastFast=-100,lastStatic=-100,lastSupport=-100;
    bool held=false;
    int update(double t,double dt,double a,double w,bool fix,double speed,double dop,bool single=false){
        if(fix){
            if(speed>=0 && speed<.30)lastLow=t;
            if(speed>.35 && (single || dop>.35))lastSupport=t;
            if(speed>.65 || (!single && speed>.36 && dop>.65))lastFast=t;
        }
        win.push_back({t,a,w});
        while(t-win.front().t>0.8)win.pop_front();
        double sum=0,sq=0,sw=0;
        for(auto x:win){sum+=x.a;sq+=x.a*x.a;sw+=x.w*x.w;}
        double n=win.size(),sd=sqrt(std::max(0.,sq/n-sum*sum/n/n)),rms=sqrt(sw/n);
        bool calm=t-win.front().t>.55 && sd<.30 && rms<.30;
        bool low=lastLow>lastFast && t-lastLow<1.65;
        bool fast=lastFast>lastLow && t-lastFast<1.45;
        quiet=calm && low ? quiet+dt:0;
        strong=sd>.75 && rms>.75 ? strong+dt:0;
        if(!held && quiet>=.30)held=true;
        if(held){
            if((strong>=.09 && fast && t-lastSupport<.25) || (strong>.20 && fast) || (strong>.45 && sd>1.6 && rms>1.35 && (t-lastSupport<1.1 || strong>1.8)) ||
                (fast && !calm && t-lastLow>1.8) || t-lastLow>3.2){
                held=false;quiet=0;return 4;
            }
            lastStatic=t;
            return calm?2:3;
        }
        return quiet>0?1:(t-lastStatic<1.25?4:0);
    }
};

