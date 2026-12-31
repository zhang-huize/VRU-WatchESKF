#pragma once
// Persistent fields [23..31]: length, count, frequency, axis xyz, count, beta, count.
// All candidate and pose-validation state belongs to the current session only.
struct Personal {
    using V=Eigen::Vector3d;
    bool enabled=false,verified=false;
    V axis=V::Zero(),candidate=V::Zero();
    double length=0,hz=0,beta=15,checkAt=-5,badLength=0;
    int steps=0,poses=0,angles=0,changes=0;
    void load(const double *d){
        enabled=true;
        if(d[23]>=.25 && d[23]<=1.25 && d[25]>=.7 && d[25]<=1.3 && d[24]>=1 && d[24]<=20){
            length=d[23];steps=int(d[24]);hz=d[25];
        }
        V a(d[26],d[27],d[28]);
        if(abs(a.norm()-1)<.01 && d[29]>=1 && d[29]<=20){
            axis=a.normalized();poses=int(d[29]);
            if(d[30]>=-35 && d[30]<=35 && d[31]>=1 && d[31]<=20){
                beta=d[30];angles=int(d[31]);
            }
        }
    }
    void save(double *d)const{
        d[23]=length;d[24]=steps;d[25]=hz;
        d[26]=axis.x();d[27]=axis.y();d[28]=axis.z();d[29]=poses;
        d[30]=beta;d[31]=angles;
    }
    void learnStep(double l,double f){
        if(steps && abs(length-l)>.15){
            if(!badLength || abs(l-badLength)>.06){badLength=l;return;}
            steps=0;
        }
        badLength=0;
        double gain=1./min(steps+1,6);
        length+=gain*(l-length);hz+=gain*(f-hz);steps=min(20,steps+1);
    }
    bool matches(V n)const{return poses && abs(n.dot(axis))>.94;}
    void observeAxis(V n){
        if(poses && !matches(n)){
            verified=false;
            if(abs(candidate.dot(n))<.97)changes=0;
            candidate=n;
            if(++changes<3)return;
            poses=angles=0;beta=15;
        }
        changes=0;
        if(axis.dot(n)<0 && poses)n=-n;
        axis=(min(poses,7)*axis+n).normalized();
        poses=min(20,poses+1);verified=true;
    }
    // Approximate the dominant horizontal direction at twice the swing frequency.
    // Work in the final wrist frame.
    template<class History> void angle(const History& hist,double f){
        V g=V::Zero(),A[40];
        Eigen::Quaterniond R=Eigen::Quaterniond::Identity();
        for(int i=39;i>=0;i--){
            A[i]=R*hist[i].a;g+=A[i];
            if(i) {
                V w=.05*(hist[i].w+hist[i-1].w);
                if(w.norm()>1e-9)R=R*Eigen::Quaterniond(Eigen::AngleAxisd(-w.norm(),w.normalized()));
            }
        }
        if(abs(g.norm()/40-9.81)>1.1)return;
        V k=g.normalized(),n=axis.z()<0?-axis:axis;
        if(abs(k.dot(n))>.65)return;
        V e=k.cross(n).normalized(),side=e.cross(k);
        double x=0,y=0,u=0,v=0;
        for(int i=1;i<39;i++){
            double phase=4*M_PI*f*i*.1;
            double taper=pow(sin(M_PI*i/39),2);
            V h=A[i]-g/40;
            double a=h.dot(e),b=h.dot(side);
            x+=a*taper*cos(phase);y+=b*taper*cos(phase);
            u+=a*taper*sin(phase);v+=b*taper*sin(phase);
        }
        double xx=x*x+u*u,yy=y*y+v*v,xy=x*y+u*v;
        if(xx+yy<25 || hypot(xx-yy,2*xy)<.75*(xx+yy))return;
        double estimate=atan2(2*xy,xx-yy)*90/M_PI;
        if(abs(estimate)>35 || (angles && abs(estimate-beta)>15))return;
        beta+=(estimate-beta)/min(angles+1,8);angles=min(20,angles+1);
    }
    double launchBeta(V n)const{
        if(!enabled || angles<3 || poses<3 || !matches(n))return M_PI/12;
        return (15+clamp(.35*(beta-15),-7.,7.))*M_PI/180;
    }
};

