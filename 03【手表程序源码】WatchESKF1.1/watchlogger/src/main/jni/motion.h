#pragma once
#include <deque>
#include <numeric>
#include "stride.h"
#include "personal.h"
struct Motion {
    using V=Eigen::Vector3d;
    using M=Eigen::Matrix3d;
    struct Sample {V w; double mag; V a;};
    Personal person;
    deque<Sample> hist;
    deque<double> rates;
    StepLength stride;
    V up=V::Zero();
    double heading=NAN,yawBias=0,stepYaw,obs,sd;
    bool turn;
    double deviation(int i,int n){
        double s=0,q=0;
        for(int j=i;j<i+n;j++){double y=hist[j].mag;s+=y;q+=y*y;}
        return sqrt(max(0.,q/n-pow(s/n,2)));
    }
    void step(V w,V a,bool held,double speed,double bearing,const double* d){
        if(held){hist.clear();rates.clear();}
        hist.push_back({w,a.norm(),a});
        if(hist.size()>40)hist.pop_front();
        int size=hist.size();
        if(up.isZero())up=a.normalized();
        if(w.norm()>1e-9)up=Eigen::AngleAxisd(-.1*w.norm(),w.normalized())*up;
        up=(up+(held?.2:.035)*(a/9.81-up)).normalized();
        V mean=V::Zero(),axis=V::Zero();
        M cov=M::Zero();
        double mag=0,recent=0;
        for(int i=0;i<size;i++){
            V g=hist[i].w;
            mean+=g; cov+=g*g.transpose(); mag+=g.norm();
            if(i>=size-6)recent+=g.norm();
        }
        mag/=size;recent/=min(size,6);
        if(size>=10){
            cov=(cov-mean*mean.transpose()/size)/(size-1);
            Eigen::SelfAdjointEigenSolver<M> eig(cov);
            if(eig.eigenvalues()[2]>max(.18,.76*cov.trace())){
                axis=eig.eigenvectors().col(2);
                if(axis.z()<0)axis=-axis;
            }
        }
        V measured=axis;
        if(person.enabled && !axis.isZero()){
            if(!person.matches(axis))person.verified=false;
            else if(person.poses>=2 && size>=15){
                V n=person.axis;
                if(n.dot(axis)<0)n=-n;
                axis=(.8*axis+.2*n).normalized();
            }
        }
        double c=up.dot(axis),rate=-w.dot(up),dev=deviation(0,size);
        if(!axis.isZero() && abs(c)<.85 && !held)rate=-w.dot(up-c*axis)/(1-c*c);
        rates.push_back(clamp(rate,-3.,3.));if(rates.size()>12)rates.pop_front();
        double yaw=accumulate(rates.begin(),rates.end(),0.)/rates.size()-yawBias;
        turn=!held && abs(yaw)>.34;
        stepYaw=held?0:.1*yaw*clamp((abs(yaw)-.13)/.23,0.,1.);
        heading=remainder(heading+stepYaw,2*M_PI);
        if(speed>=.35 && isfinite(bearing)){
            if(!isfinite(heading))heading=bearing;
            else{
                double err=remainder(bearing-heading,2*M_PI);
                if(!turn && abs(err)<.4)yawBias=clamp(.98*yawBias-.04*err,-.2,.2);
                double corr=clamp((turn?.66:.42)*err,-.9,.9);
                heading=remainder(heading+corr,2*M_PI);stepYaw+=corr;
            }
        }
        stride.weight=0;stride.source=0;obs=sd=0;
        if(turn || held)stride.path.clear();
        if(!d[7])return;
        stride.source=1;
        if(speed<0){stride.path.clear();return;}
        sd=speed>=.65?.20:.30;
        double hz=NAN,prior=NAN;
        if(size>=10 && speed>.35 && mag>1.6 && dev>1.5 && recent>.85){
            prior=1.05;
            if(size>=25){
                double best=-1;
                for(int k=70;k<=130;k++){
                    V x=V::Zero(),y=V::Zero();
                    for(int i=0;i<size;i++){
                        double p=2*M_PI*k*i/1000;
                        x+=cos(p)*hist[i].w;y+=sin(p)*hist[i].w;
                    }
                    double energy=x.squaredNorm()+y.squaredNorm();
                    if(energy>best){best=energy;hz=k*.01;}
                }
                prior=1.31+.11*(mag-3.6)+clamp(3*(hz-.97),-.32,.32);
            }
            sd=turn?.09:.13;
        }
        bool reuse=false;
        if(person.enabled && isfinite(hz) && !held && !turn && speed>.65 && speed<=2.5 && d[11]<=10){
            if(size==40 && !measured.isZero() && abs(up.dot(measured))<.75 && d[0]-person.checkAt>=4){
                person.checkAt=d[0];
                person.observeAxis(measured);
                if(person.verified)person.angle(hist,hz);
            }
            if(person.steps>=2 && stride.samples.empty() && abs(person.hz-hz)<.12 &&
               abs(2*hz*person.length-speed)<.4 && person.matches(measured)){
                double weight=.35*min(1.,person.steps/5.);
                prior+=weight*(2*hz*person.length-prior);
                reuse=true;
            }
        }
        stride.fittedLength=0;
        obs=stride.measure({d[17],d[8]*180/M_PI,d[9]*180/M_PI,hz,speed},d[11],turn,prior);
        if(reuse){
            stride.source=4;stride.weight=.35*min(1.,person.steps/5.);
        }
        if(person.enabled && stride.fittedLength>0)person.learnStep(stride.fittedLength,stride.fittedHz);
        if(speed<.4 && recent<.55)sd=.04;
        obs=max(0.,obs);
    }
};
