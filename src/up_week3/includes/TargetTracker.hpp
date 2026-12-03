#ifndef TARGET_TRACKER_HPP
#define TARGET_TRACKER_HPP
#include "Navigation.hpp"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>
namespace navigation {
struct TargetSettings {
 double kp=.65,turn=.6,distance=1,tolerance=.2,center=.08,hold=5,timeout=1.5,reacquire=8;
 double approachGain=.3,forward=.12,reverse=.08,searchAmplitude=.4,searchFrequency=1.4,searchGain=1.5,searchSpeed=.3;
};
struct TargetResult {
 Command command;
 bool handled=false,complete=false;
 const char *state="EXPLORE";
};
class TargetTracker {
public:
 TargetTracker()=default;
 TargetTracker(const TargetTracker &other)=default;
 TargetTracker &operator=(const TargetTracker &other)=default;
 ~TargetTracker()=default;
 void missing(){_visible=false;_holdSince=-1;}
 void observe(double x,double distance,double stamp,double yaw){
  if(stamp<_last)return;
  if(stamp-_last>.6)_since=stamp;
  _x=x;_distance=distance;_last=stamp;_visible=true;
  _bearing=wrap(yaw-std::atan(x*std::tan(1.22/2)));
 }
 TargetResult step(double time,double yaw,double front,bool frontFresh,const TargetSettings &s){
  TargetResult out;
  if(_complete){out.handled=true;out.complete=true;out.state="COMPLETE";return out;}
  double age=time-_last;
  if(!_active){
   if(!_visible||age<0||age>s.timeout||time-_since<.3)return out;
   _active=true;
  }
  out.handled=true;
  if(age<0||age>s.reacquire){
   _active=false;_visible=false;_holdSince=-1;out.handled=false;return out;
  }
  if(!_visible||age>s.timeout){
   // Hold translation and search near the last image bearing, never the old
   // exploration goal. Do not count stale image time towards completion.
   _holdSince=-1;out.state="REACQUIRE_TARGET";
   // A short delivery gap must not initiate a left/right search oscillation.
   if(age<=s.timeout+1.)return out;
   double sweep=s.searchAmplitude*std::sin((age-s.timeout-1.)*s.searchFrequency);
   out.command.yaw=std::clamp(s.searchGain*wrap(_bearing+sweep-yaw),-std::min(s.searchSpeed,s.turn),std::min(s.searchSpeed,s.turn));
   return out;
  }
  out.state="TRACK_TARGET";
  // Compensate image latency using the change in estimated heading.
  double error=wrap(_bearing-yaw);
  double centerAngle=std::atan(s.center*std::tan(1.22/2));
  out.command.yaw=std::abs(error)<=centerAngle?0.:std::clamp(s.kp*error/std::tan(1.22/2),-s.turn,s.turn);
  const double cameraDistance=front+.007;
  bool range=frontFresh&&std::isfinite(cameraDistance)&&std::abs(cameraDistance-_distance)<.30;
  bool centered=std::abs(_x)<=s.center&&std::abs(error)<=centerAngle;
  if(centered&&range&&std::abs(cameraDistance-s.distance)<=s.tolerance){
   out.state="HOLD_TARGET";
   out.command={};if(_holdSince<0)_holdSince=time;
   // Completion needs a new image confirming the end of the hold interval.
   if(_last-_holdSince>=s.hold){_complete=true;out.complete=true;out.state="COMPLETE";}
  }else{
   _holdSince=-1;
   if(centered)out.command.x=std::clamp(s.approachGain*((range?cameraDistance:_distance)-s.distance),-s.reverse,s.forward);
  }
  return out;
 }
 std::string diagnostics(double time)const{
  std::ostringstream out;
  out<<" target_age="<<(time-_last)<<" target_visible="<<_visible
     <<" target_offset="<<_x<<" image_distance="<<_distance
     <<" hold_seconds="<<(_holdSince<0?0.:time-_holdSince);
  return out.str();
 }
 void interrupt(){_holdSince=-1;}
private:
 double _last=-1e9,_since=-1e9,_x=0,_distance=0,_bearing=0,_holdSince=-1;
 bool _visible=false,_active=false,_complete=false;
};
}
#endif
