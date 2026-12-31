double cv4=0,ds4=0,pp4=0,pv4=0,vv4=0;
#include "candidate.h"
#include <iostream>
double backfill=0;
#include <algorithm>
#include "stop_gate.h"
double launchUntil=-1;
bool stationary=false,restart=false,launch=false;
double flowTrust=0;
#include "gi_engine.h"
#include <fstream>
#include "common/earth.h"
using namespace std;
int variant; double yawStep,activeUntil=-1,cap,sideSD,noise,turning;
double vn,ve,sigma,swingN,swingE;
Vector3d anchor;
double course,travel,lateral;
double lateralUsed,persistent,threshold,sensitivity,steering,maxRelax, gateMin, applied;
Eigen::Vector2d previousError=Eigen::Vector2d::Zero(),olderError=Eigen::Vector2d::Zero();
int main(int argc,char** argv){
    const bool streaming=argc==2 && string(argv[1])=="--stream";
    const bool enhanced=streaming || argc==1;
    if(!enhanced && (argc>2 || (argc==2 && string(argv[1])!="--baseline")))return 1;
    bool enabled=enhanced;
    Candidate buffer;
    variant=2;cap=.65;sideSD=.065;noise=.8;
    threshold=1.2;sensitivity=.022;steering=.085;gateMin=6.5;maxRelax=100;
    Vector3d fixPosition;
    auto& in=cin;
    auto& out=cout;
    out<<setprecision(15);
    GINSOptions o{};
    auto &s=o.initstate;
    auto &u=o.initstate_std;
    auto &n=o.imunoise;
    double t;
    if(!(in>>t>>s.pos.x()>>s.pos.y()>>s.pos.z()>>s.euler.x()>>s.euler.y()>>s.euler.z()))return 2;
    u.pos<<5,5,10;
    u.vel.setConstant(2);
    u.euler<<0.15,0.15,1.5;
    n.gyr_arw.setConstant(.008);
    n.acc_vrw.setConstant(1.2);
    n.gyrbias_std.setConstant(.003);
    n.accbias_std.setConstant(.08);
    n.gyrscale_std.setConstant(.001);
    n.accscale_std.setConstant(.001);
    n.corr_time=3600;
    u.imuerror={n.gyrbias_std,n.accbias_std,n.gyrscale_std,n.accscale_std};
    anchor=s.pos; GIEngine engine(o);
    IMU m{};
    m.time=t;
    engine.addImuData(m,true);
    bool acquired=false;
    int fix; StopGate gate; double watch=-1,dop=-1; int state=0; double lastFix=-100;
    Vector3d avg=Vector3d::Zero(), last=avg;
    double duration=0;
    while(in>>m.time>>m.dtheta.x()>>m.dtheta.y()>>m.dtheta.z()
          >>m.dvel.x()>>m.dvel.y()>>m.dvel.z()>>fix>>yawStep>>turning){
        m.dt=m.time-t;
        if(!(m.dt>=.07 && m.dt<=.25)){cerr<<"Invalid 10 Hz interval "<<m.dt<<" at "<<m.time<<endl;return 3;}
        buffer.push(m.time,m.dt,m.dvel.norm()/m.dt,m.dtheta.norm()/m.dt);
        backfill=0;
        t=m.time;
        sigma=0;
        if(variant==2 && !fix) course+=yawStep;
        if(fix){
            lastFix=t; GNSS g{};
            g.time=t;
            double sd;
            in>>g.blh.x()>>g.blh.y()>>g.blh.z()>>sd>>vn>>ve>>sigma;
            in>>course>>travel>>lateral >>watch;
            if(!streaming) in>>dop;
            if(!in)return 2;
            if(variant==0) lateral=sigma=0;
            g.std<<sd,sd,2*sd;
            Vector3d swing=last-avg/max(duration,1e-6);
            swingN=swing.x();
            swingE=swing.y();
            duration=0;
            avg.setZero();
            fixPosition=g.blh;engine.addGnssData(g);
        }
        bool wasHeld=stationary;
        state=gate.update(t,m.dt,m.dvel.norm()/m.dt,m.dtheta.norm()/m.dt,fix,watch,dop,streaming);
        stationary=variant==2 && state>=2 && state<=3;
        restart=variant==2 && !stationary && t-gate.lastStatic<4.;
        if(variant==2 && m.dt>.05 && !fix && t-lastFix<2.1 && activeUntil<t && t-activeUntil<1.05) activeUntil+=1.;
        if(restart && activeUntil<t){activeUntil=t+1.15; yawStep=0;}
        if(state==1 && !stationary && gate.lastStatic<t-2 && lastFix>0){
            activeUntil=t+1.15;
        }
        // Only increase process uncertainty when a release coincides with a supported speed fix.
        launch=wasHeld && !stationary && fix && lateral>0 && sigma>0 &&
               watch>.35 && (streaming || (dop>.35 && std::abs(watch-dop)<.65));
        if(launch && gate.strong>.08 && watch<1.1)launchUntil=t+1.5;
        if(stationary || (fix && watch>=0 && watch<.25))launchUntil=-1;
        if(launch){
            vn=std::clamp(streaming ? watch : .55*watch+.45*dop,.0,2.5);
            if(enabled && gate.strong>.08 && !turning && watch<1.3){
                vn=buffer.recover(vn);
                backfill=buffer.shift;
            }
            sigma=std::max(.18,std::min(.28,sigma));
        }
        if(stationary){ lateral=sigma=turning=yawStep=0;activeUntil=t+1.15; }
        if(fix && lateral>0 && sigma>0) acquired=true;
        if(!acquired && !stationary){
            activeUntil=t+1.15;
            if(fix && watch>=0 && watch<.65 && m.dtheta.norm()/m.dt>.3){
                lateral=.1; sigma=.35; vn=watch;
            }
        }
        noise=restart||stationary||turning||!acquired ? .8 : .13;
        if(!(in>>cv4>>ds4>>pp4>>pv4>>vv4))return 5;
        if(!wasHeld || stationary || !fix || lateral<=0 || sigma<=0)cv4=0;
        // Never integrate uncorrected wrist accelerations through a fix outage.
        if(streaming) activeUntil=t+1.15;
        engine.addImuData(m);
        engine.newImuProcess();
        auto a=engine.getNavState();
        if(fix) {
            anchor=a.pos;
            olderError=previousError;
            previousError=(Earth::DR(anchor)*(fixPosition-anchor)).head<2>();
        }
        last=a.vel;
        avg+=last*m.dt;
        duration+=m.dt;
        out<<t<<" "<<a.pos.transpose()<<" "<<a.vel.transpose()<<" "<<sigma<<" "<<lateralUsed<<" "<<persistent<<" "<<applied<<" "<<state<<" "<<stationary<<" "<<backfill<<" "<<buffer.seconds;
        out<<endl;
    }
    return in.eof()?0:2;
}



