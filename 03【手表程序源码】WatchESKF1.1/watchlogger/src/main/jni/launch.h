// Original launch equations with the default arm geometry.
struct LaunchWindow {
    using V=Eigen::Vector3d;
    struct Frame {V w,a;};
    deque<Frame> buf;
    deque<double> history;
    double speed=0,dist=0,early=0,peak=0,p=0,q=0,r=0;
    int age=0;
    void clear(){
        speed=dist=early=peak=p=q=r=0;age=0;history.clear();
    }
    void update(V w,V a,bool held,const Personal& person){
        cv4=ds4=pp4=pv4=vv4=0;
        buf.push_back({w,a});if(buf.size()>45)buf.pop_front();
        int j=int(buf.size())-1;
        if(!held){clear();return;}
        if(!age && j>=16 && min(w.norm(),buf[j-1].w.norm())>.55)age=1;
        if(!age)return;
        if(w.norm()>8 || age>20 || (age>3 && max({w.norm(),buf[j-1].w.norm(),buf[j-2].w.norm()})<.4)){
            clear();return;
        }
        int i=j-age;
        V k=V::Zero();
        for(int z=i-14;z<i;z++)k+=buf[z].a;
        k.normalize();
        Eigen::Quaterniond R=Eigen::Quaterniond::Identity();
        Eigen::Matrix3d cov=Eigen::Matrix3d::Zero();
        V W[21],sum=V::Zero();
        double sq=0;
        for(int z=i;z<=j;z++){
            V g=buf[z].w;
            Eigen::Quaterniond half(Eigen::AngleAxisd(.05*g.norm(),g.normalized()));
            auto mid=R*half;R=mid*half;
            W[z-i]=mid*g;
            V b=mid*buf[z].a,h=W[z-i]-k*k.dot(W[z-i]);
            cov+=h*h.transpose();sum+=b;sq+=pow(b.dot(k),2);
        }
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
        V n=eig.eigenvectors().col(2);if(n.z()<0)n=-n;
        V e=k.cross(n).normalized();
        double theta=.21,amp=0,om=0,beta=person.launchBeta(n),co=cos(beta);
        for(int z=0;z<=age;z++){
            om=W[z].dot(n);theta+=.1*om;amp=max(amp,abs(om));
        }
        double u=.1*sum.dot(co*e+sin(beta)*e.cross(k))-.45*min(1.,amp/1.5)*om*cos(theta)*co;
        history.push_back(u);if(history.size()>5)history.pop_front();
        double values[5];copy(history.begin(),history.end(),values);
        int len=history.size();sort(values,values+len);
        double med=.5*(values[len/2]+values[(len-1)/2]);
        double var=sq/(age+1)-pow(sum.dot(k)/(age+1),2);
        if(age>=3 && eig.eigenvalues()[2]>.78*max(1e-9,cov.trace()) && n.z()>.65 && var>.38*.38 && amp>.45 && med>.18)
            early=min({.85,early+.24,max(early-.02,med)});
        else early=max(0.,early-.025);
        peak=max(peak,u);
        double old=speed,target=min(1.3,max(early,.8*peak+.2*u));
        speed=early>.03?clamp(target,old-.04,old+.25):max(0.,old-.1);
        dist+=.05*(old+speed);
        p+=.2*q+.01*r+.000025*2.56;q+=.1*r+.0005*2.56;r+=.01*2.56;
        age++;
        if(speed>.15){cv4=speed;ds4=dist;pp4=p+.04;pv4=q;vv4=r+.09;}
    }
};
