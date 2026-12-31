#pragma once
#include <algorithm>
#include <cmath>
#include <deque>
// Wrist-specific force is not pedestrian acceleration. Recover an activity-weighted
// ramp ending at the first corroborated velocity. No retrospectively emitted states.
struct Candidate {
 struct Tick {double t,dt,a,w;};
 std::deque<Tick> h;
 double seconds=0,shift=0;
 void push(double t,double dt,double acc,double omega){
   seconds=shift=0;
   if(dt>.21) h.clear();
   h.push_back({t,dt,std::abs(acc-9.81),omega});
   while(t-h.front().t>2.) h.pop_front();
 }
 double recover(double velocity){
   double quiet=0,energy=0,duration=0,active=0;
   for(auto it=h.rbegin();it!=h.rend();++it){
     auto u=*it;
     bool motion=u.w>.60 || u.a>.7;
     quiet=motion?0:quiet+u.dt;
     if(quiet>.19 || duration+u.dt>1.65) break;
     duration+=u.dt;
     if(motion) active+=u.dt;
     energy+=u.dt*std::min(4.,u.a)*std::min(4.,u.a);
   }
   if(active<.40 || energy<.25)return velocity;
   seconds=active;
   // Bound the end speed by the uncertainty of the lagging GNSS fix.
   double v=std::clamp(.55*velocity+.45*std::min(1.45,active*std::sqrt(energy/duration)*.55),
                        velocity,std::min(velocity+.6,2.5));
   double elapsed=0;
   for(auto u:h){
     if(u.t<=h.back().t-duration+1e-6)continue;
     if(u.w>.6 || u.a>.7){
       shift+=u.dt*v*(elapsed+.5*u.dt)/active;
       elapsed+=u.dt;
     }
   }
   // At the short-window boundary the first wrist excursion may precede foot motion.
   shift*=std::clamp((active-.40)/.85,0.,1.);
   shift=std::min(1.1,shift);
   return v;
 }
};
