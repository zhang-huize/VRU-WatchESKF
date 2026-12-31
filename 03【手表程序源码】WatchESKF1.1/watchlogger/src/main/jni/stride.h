#pragma once
#include <algorithm>
#include <cmath>
#include <deque>
#include <vector>

// Only unfiltered GNSS fixes enter this fit. A new window affects subsequent fixes.
struct StepLength {
    struct Point {double t,lat,lon,hz,speed;};
    std::vector<Point> path;
    std::deque<double> samples;
    double fittedHz=0,fittedLength=0;
    double last=NAN,updated=0,length=NAN,weight=0;
    int source=0; // none, raw, fallback, distance
    static double median(std::vector<double> v){
        std::sort(v.begin(),v.end());
        return .5*(v[v.size()/2]+v[(v.size()-1)/2]);
    }
    void fit(){
        const int n=path.size();
        if(n<10)return;
        const auto &a=path.front();
        double east=111195*std::cos(a.lat*M_PI/180);
        std::vector<double> freq,speed;
        double steps=0,s=0,x=0,y=0,ss=0,sx=0,sy=0,rr=0;
        for(int i=0;i<n;i++){
            const auto &p=path[i];
            if(i)steps+=(p.t-path[i-1].t)*(p.hz+path[i-1].hz);
            double north=111195*(p.lat-a.lat),e=east*(p.lon-a.lon);
            freq.push_back(p.hz);speed.push_back(p.speed);
            s+=steps;x+=north;y+=e;ss+=steps*steps;sx+=steps*north;sy+=steps*e;
            rr+=north*north+e*e;
        }
        auto limits=std::minmax_element(freq.begin(),freq.end());
        if(*limits.second-*limits.first>.20)return;
        ss-=s*s/n;
        if(ss<=0)return;
        double l=std::hypot(sx-s*x/n,sy-s*y/n)/ss;
        double mse=(rr-(x*x+y*y)/n-l*l*ss)/n;
        if(mse>6.25 || l<.25 || l>1.25 || std::abs(2*l*median(freq)-median(speed))>.40)return;
        fittedHz=median(freq);fittedLength=l;
        samples.push_back(l);
        if(samples.size()>5)samples.pop_front();
        length=median({samples.begin(),samples.end()});
        updated=path.back().t;
    }
    double measure(Point p,double sd,bool turn,double prior){
        source=1;weight=0;
        if(!(p.t>last && p.t-last<=2.5))path.clear();
        last=p.t;
        if(p.t-updated>180){samples.clear();length=NAN;}
        if(!std::isfinite(prior)){path.clear();return p.speed;}
        source=2;
        if(std::isfinite(p.hz) && !samples.empty() && p.speed<=3){
            std::vector<double> dev;
            for(double l:samples)dev.push_back(std::abs(l-length));
            weight=.6*std::min(1.,samples.size()/3.)/(1+std::pow(median(dev)/.08,2));
            if(turn)weight*=.5;
            prior+=weight*(2*p.hz*length-prior);
            source=3;
        }
        double z=p.speed+.60*std::clamp(prior-p.speed,-.85,.85);
        if(!std::isfinite(p.hz) || turn || p.speed>3 || !(sd>0 && sd<=10) ||
           !std::isfinite(p.lat+p.lon))path.clear();
        else {
            path.push_back(p);
            if(p.t-path.front().t>=14){fit();path.clear();path.push_back(p);}
        }
        return z;
    }
};
