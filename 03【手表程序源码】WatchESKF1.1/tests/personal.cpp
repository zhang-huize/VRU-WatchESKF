#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cassert>
using namespace std;
#include "../watchlogger/src/main/jni/personal.h"
int main(){
    double d[32]={};
    Personal p;
    p.load(d);
    using V=Eigen::Vector3d;
    V a(0,0,1),b(1,0,0);
    for(int i=0;i<4;i++)p.observeAxis(i%2?-a:a);
    assert(p.matches(a)&&!p.matches(b));
    p.angles=4;p.beta=30;
    p.learnStep(.75,1);p.learnStep(.73,1);p.save(d);
    Personal q;q.load(d);
    assert(q.steps==2&&abs(q.length-.74)<1e-9&&q.matches(a));
    assert(q.launchBeta(a)>M_PI/12&&q.launchBeta(b)==M_PI/12);
    q.observeAxis(b);q.observeAxis(b);
    assert(q.matches(a)&&!q.verified);
    q.observeAxis(b);
    assert(q.matches(b)&&!q.matches(a)&&q.angles==0&&q.beta==15);
    q.learnStep(.35,1);assert(q.steps==2);
    q.learnStep(.36,1);assert(q.steps==1&&q.length==.36);
    d[23]=NAN;d[26]=100;
    Personal z;z.load(d);assert(!z.steps&&!z.poses&&!z.angles);
}
