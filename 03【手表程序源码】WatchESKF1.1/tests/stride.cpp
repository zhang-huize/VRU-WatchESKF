#include "../watchlogger/src/main/jni/stride.h"
#include <cassert>
int main(){
    for(double length:{.43,.70,.91}){
        StepLength s;
        auto point=[&](int t,bool turn=false,double sd=4.){
            return s.measure({double(t),40+2*t*length/111195,116,1,2*length},sd,turn,1.31);
        };
        for(int t=0;t<=14;t++)point(t);
        assert(std::abs(s.length-length)<1e-7 && s.weight==0);
        for(int t=15;t<=43;t++)point(t);
        assert(std::abs(s.weight-.6)<1e-7 && s.source==3);
        point(44,true);
        assert(std::abs(s.weight-.3)<1e-7 && s.path.empty());
        point(240);
        assert(std::isnan(s.length));
        for(int t=241;t<300;t++)point(t,t%9==8,t%10==0?15:4);
        assert(std::isnan(s.length));
    }
}
