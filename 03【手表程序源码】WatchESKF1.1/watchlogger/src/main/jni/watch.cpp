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
int filterMode; double yawStep,activeUntil=-1,cap,sideSD,noise,turning;
double vn,ve,sigma,swingN,swingE;
Vector3d anchor;
double course,travel,lateral;
double lateralUsed,persistent,threshold,sensitivity,steering,maxRelax, gateMin, applied;
Eigen::Vector2d previousError=Eigen::Vector2d::Zero(),olderError=Eigen::Vector2d::Zero();
#include <memory>
#include "motion.h"
double protectUntil,correction;
int protectedEpochs;
struct Session {
#include "launch.h"
    LaunchWindow preview;
    Motion motion;
    unique_ptr<GIEngine> impl;
    IMU m{};
    double t=-.1;
    Vector3d fixPosition;
    Candidate buffer;
    bool acquired=false;
    int fix; StopGate gate; double watch=-1; int state=0; double lastFix=-100;
    Vector3d avg=Vector3d::Zero(), last=avg;
    double duration=0;
    Session(Vector3d pos, Vector3d gravity) {
    stationary=restart=launch=false; activeUntil=launchUntil=protectUntil=-1;
    flowTrust=correction=course=lateral=travel=vn=ve=swingN=swingE=0; protectedEpochs=0;
    previousError.setZero();olderError.setZero();
    filterMode=2;cap=.65;sideSD=.065;noise=.8;
    threshold=1.2;sensitivity=.022;steering=.085;gateMin=6.5;maxRelax=100;
    GINSOptions o{};
    auto &s=o.initstate;
    auto &u=o.initstate_std;
    auto &n=o.imunoise;
    s.pos=pos; s.euler<<atan2(-gravity.y(),-gravity.z()),atan2(gravity.x(),hypot(gravity.y(),gravity.z())),0;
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
    anchor=s.pos; impl=make_unique<GIEngine>(o); m.time=t; impl->addImuData(m,true);
    }
    void tick(double *d) {
        auto& engine=*impl;
        Vector3d w=Eigen::Map<Vector3d>(d+1), accel=Eigen::Map<Vector3d>(d+4);
        m.time=d[0];m.dtheta=.1*w;m.dvel=.1*accel;
        fix=d[7]!=0; watch=fix?d[12]:-1;
        motion.step(w,accel,stationary,watch,d[13],d);
        yawStep=motion.stepYaw; turning=motion.turn;
        m.dt=m.time-t;
        buffer.push(m.time,m.dt,m.dvel.norm()/m.dt,m.dtheta.norm()/m.dt);
        backfill=0;
        t=m.time;
        sigma=0;
        if(filterMode==2 && !fix) course+=yawStep;
        if(fix){
            lastFix=t; GNSS g{};
            g.time=t;
            double sd=d[11]; g.blh=Eigen::Map<Vector3d>(d+8);
            vn=motion.obs;ve=watch>.65 && sd<=10;sigma=motion.sd;
            course=isfinite(motion.heading)?motion.heading:0;travel=2.1;lateral=isfinite(motion.heading)?.13:0;
            g.std<<sd,sd,2*sd;
            Vector3d swing=last-avg/max(duration,1e-6);
            swingN=swing.x();
            swingE=swing.y();
            duration=0;
            avg.setZero();
            fixPosition=g.blh;engine.addGnssData(g);
        }
        bool wasHeld=stationary;
        state=gate.update(t,m.dt,m.dvel.norm()/m.dt,m.dtheta.norm()/m.dt,fix,watch);
        stationary=filterMode==2 && state>=2 && state<=3;
        restart=filterMode==2 && !stationary && t-gate.lastStatic<4.;
        if(filterMode==2 && m.dt>.05 && !fix && t-lastFix<2.1 && activeUntil<t && t-activeUntil<1.05) activeUntil+=1.;
        if(restart && activeUntil<t){activeUntil=t+1.15; yawStep=0;}
        if(state==1 && !stationary && gate.lastStatic<t-2 && lastFix>0){
            activeUntil=t+1.15;
        }
        // Only increase process uncertainty when a release coincides with a supported speed fix.
        launch=wasHeld && !stationary && fix && lateral>0 && sigma>0 &&
               watch>.35;
        if(launch && gate.strong>.08 && watch<1.1)launchUntil=t+1.5;
        if(stationary || (fix && watch>=0 && watch<.25))launchUntil=-1;
        if(launch){
            vn=std::clamp(watch,.0,2.5);
            if(gate.strong>.08 && !turning && watch<1.3){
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
        
        preview.update(w,accel,wasHeld,motion.person);
        if(!wasHeld || stationary || !fix || lateral<=0 || sigma<=0)cv4=0;
        activeUntil=t+1.15;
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
        if(stationary && watch<.35)motion.heading=NAN;
        d[0]=a.pos.x()*180/M_PI; d[1]=a.pos.y()*180/M_PI;
        d[2]=fmod(motion.heading*180/M_PI+360,360);
        d[4]=state;
        d[18]=motion.stride.length;
        d[19]=motion.stride.samples.size();
        d[20]=motion.stride.source;
        d[21]=motion.stride.weight;
        d[22]=fix && watch>=0?motion.obs:NAN;
        d[3]=stationary?preview.speed:hypot(a.vel.x(),a.vel.y());
        if(!isfinite(d[0]+d[1]+d[3]))throw runtime_error("invalid solution");
    }
};
static unique_ptr<Session> session;
void process(double *d,bool enabled){
    if(!d[0])session=make_unique<Session>(Eigen::Map<Vector3d>(d+8),Eigen::Map<Vector3d>(d+14));
    if(enabled && !d[0])session->motion.person.load(d);
    session->tick(d);
    if(enabled)session->motion.person.save(d);
}
#if defined(__ANDROID__) || defined(HOST_TEST)
#include <jni.h>
extern "C" JNIEXPORT jboolean JNICALL Java_nav_Track_step(JNIEnv* env,jclass,jdoubleArray buf){
    double d[32];
    bool enabled=env->GetArrayLength(buf)>=32;
    if(env->GetArrayLength(buf)<23)return false;
    env->GetDoubleArrayRegion(buf,0,enabled?32:18,d);
    try {process(d,enabled);}catch(...){return false;}
    env->SetDoubleArrayRegion(buf,0,enabled?32:23,d);
    return true;
}
#endif





