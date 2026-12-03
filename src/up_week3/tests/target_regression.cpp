#include "TargetTracker.hpp"
#include <cassert>
#include <iostream>
using namespace navigation;
int main(){
 TargetSettings s;TargetTracker t;
 for(int i=0;i<=5;++i)t.observe(.02,2.5,i*.1,0);
 assert(t.step(.5,0,2.493,true,s).handled);
 t.missing();auto missing=t.step(.6,0,2.493,true,s);
 assert(missing.handled&&!missing.complete&&missing.command.x==0);
 assert(std::string(missing.state)=="REACQUIRE_TARGET");
 t.observe(.01,2.5,.7,0);assert(t.step(.7,0,2.493,true,s).command.x>0);
 auto expired=t.step(9,0,2.493,true,s);assert(!expired.handled);
 // Interrupted visibility must reset the five-second completion hold.
 TargetTracker hold;
 for(int i=0;i<=40;++i){double time=i*.1;hold.observe(0,1,time,0);assert(!hold.step(time,0,.993,true,s).complete);}
 hold.missing();assert(!hold.step(4.1,0,.993,true,s).complete);
 for(int i=42;i<90;++i){double time=i*.1;hold.observe(0,1,time,0);assert(!hold.step(time,0,.993,true,s).complete);}
 bool completed=false;
 for(int i=90;i<=95;++i){double time=i*.1;hold.observe(0,1,time,0);completed=completed||hold.step(time,0,.993,true,s).complete;}
 assert(completed);
 // Old image error must not keep turning after the vehicle already aligned.
 TargetTracker delayed;
 for(int i=0;i<=5;++i)delayed.observe(.3,1,i*.1,0);
 double aligned=-std::atan(.3*std::tan(1.22/2));
 assert(delayed.step(.5,aligned,.993,true,s).command.yaw==0);
 delayed.missing();assert(delayed.step(.7,aligned,.993,true,s).command.yaw==0);
 // Recorded delivery gaps (~1.2 s) must allow a continuous, verified hold.
 TargetTracker intermittent;
 bool sparseComplete=false;
 for(int i=0;i<=160;++i){
  double time=i*.05;
  if(i%24==0)intermittent.observe(.06,1.16,time,0);
  auto result=intermittent.step(time,0,1.153,true,s);
  if(result.complete){assert(time>=5.3);sparseComplete=true;}
 }
 assert(sparseComplete);
 // Timer advancement alone cannot complete without an image at the hold end.
 TargetTracker stale;
 for(int i=0;i<=48;++i){double time=i*.1;stale.observe(0,1,time,0);assert(!stale.step(time,0,.993,true,s).complete);}
 assert(!stale.step(5.5,0,.993,true,s).complete);
 assert(!stale.step(6.4,0,.993,true,s).complete);
 stale.observe(0,1,6.5,0);assert(!stale.step(6.5,0,.993,true,s).complete);
 // Losing fresh range must reset the hold even with regular detections.
 TargetTracker rangeLost;
 for(int i=0;i<=40;++i){double time=i*.1;rangeLost.observe(0,1,time,0);rangeLost.step(time,0,.993,true,s);}
 assert(!rangeLost.step(4.1,0,.993,false,s).complete);
 for(int i=42;i<=90;++i){double time=i*.1;rangeLost.observe(0,1,time,0);assert(!rangeLost.step(time,0,.993,true,s).complete);}
 TargetTracker copied(hold);copied=hold;assert(copied.step(10,0,.993,true,s).complete);
 std::cout<<"Target acquisition, dropout, reacquisition, timeout and continuous-hold tests passed\n";
}
