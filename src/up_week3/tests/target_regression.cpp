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
 TargetTracker copied(hold);copied=hold;assert(copied.step(10,0,.993,true,s).complete);
 std::cout<<"Target acquisition, dropout, reacquisition, timeout and continuous-hold tests passed\n";
}
