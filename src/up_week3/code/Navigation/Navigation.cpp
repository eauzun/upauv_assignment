#include "Navigation.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
namespace navigation {
namespace { constexpr double BodyRadius=.358; constexpr double Infinity=1e20;
 const int DX[8]={1,-1,0,0,1,1,-1,-1};
 const int DY[8]={0,0,1,-1,1,-1,1,-1}; }
double wrap(double a) { return std::atan2(std::sin(a),std::cos(a)); }
Navigation::Navigation(): _evidence(Size*Size,0),_distance(Size*Size,0),
 _seen(Size*Size,0),_free(Size*Size,0),_goal(-1),_lastPlan(-100),
 _progressTime(0),_bestDistance(Infinity),_status("WAIT_SCAN") {}
Navigation::Navigation(const Navigation &other)=default;
Navigation &Navigation::operator=(const Navigation &other)=default;
Navigation::~Navigation()=default;
int Navigation::cell(double x,double y) const {
 int c=static_cast<int>(std::floor(x/Resolution+Size/2.));
 int r=static_cast<int>(std::floor(y/Resolution+Size/2.));
 return c>=0&&c<Size&&r>=0&&r<Size ? r*Size+c:-1;
}
Pose Navigation::point(int i) const { return {(i%Size+.5-Size/2.)*Resolution,(i/Size+.5-Size/2.)*Resolution,0}; }
void Navigation::observe(const Pose &pose,const std::vector<Beam>& beams,double maximum) {
 _beams=beams; _scanPose=pose;
 // Apply one inverse-sensor update per cell per scan. Endpoints always win
 // over free rays in the same scan; dense rays cannot erase a thin wall.
 std::vector<unsigned char> marks(Size*Size,0);
 for(const auto &b:beams) {
  if(std::isnan(b.range)||b.range<.05) continue;
  const double d=std::min(b.range,maximum), a=pose.yaw+b.angle;
  const bool hit=std::isfinite(b.range)&&b.range<maximum-.03;
  const int end=cell(pose.x+d*std::cos(a),pose.y+d*std::sin(a));
  for(double s=0;s<d-.04;s+=Resolution*.45) {
   int i=cell(pose.x+s*std::cos(a),pose.y+s*std::sin(a));
   if(i>=0) marks[i]|=1;
  }
  if(hit&&end>=0) marks[end]|=2;
 }
 for(int i=0;i<Size*Size;++i) if(marks[i]) {
  _seen[i]=1;
  _evidence[i]=std::clamp(_evidence[i]+((marks[i]&2)?1.4f:-.55f),-4.f,4.f);
 }
}
void Navigation::buildClearance(double radius) {
 using Item=std::pair<double,int>;
 std::priority_queue<Item,std::vector<Item>,std::greater<Item>> q;
 std::fill(_distance.begin(),_distance.end(),Infinity);
 for(int i=0;i<Size*Size;++i) if(_evidence[i]>.7) { _distance[i]=0; q.push({0,i}); }
 while(!q.empty()) {
  auto [d,i]=q.top();q.pop(); if(d>_distance[i]+1e-6)continue;
  if(d>1.2)continue;
  for(int k=0;k<8;++k) {
   int x=i%Size+DX[k],y=i/Size+DY[k]; if(x<0||y<0||x>=Size||y>=Size)continue;
   int n=y*Size+x;double nd=d+Resolution*(k<4?1:1.41421356237);
   if(nd+1e-6<_distance[n]) { _distance[n]=nd;q.push({nd,n}); }
  }
 }
 // Half-cell diagonal guards against grid quantisation of wall surfaces.
 for(int i=0;i<Size*Size;++i) _free[i]=_seen[i]&&_evidence[i]<0&&_distance[i]>radius+.089;
}
bool Navigation::line(int a,int b) const {
 if(a<0||b<0)return false;
 int count=std::max(std::abs(a%Size-b%Size),std::abs(a/Size-b/Size))*2+1;
 for(int k=0;k<=count;++k) {
  double t=static_cast<double>(k)/count;
  int x=static_cast<int>(std::round(a%Size+(b%Size-a%Size)*t));
  int y=static_cast<int>(std::round(a/Size+(b/Size-a/Size)*t));
  if(!_free[y*Size+x])return false;
 }
 return true;
}
bool Navigation::plan(const Pose &pose,double time,double radius) {
 buildClearance(radius);
 int start=cell(pose.x,pose.y);_route.clear();
 if(start<0||!_free[start]) { _status="CLEARANCE_RECOVERY";return false; }
 if(_goal>=0&&!_free[_goal])_goal=-1;
 std::vector<unsigned char> frontier(Size*Size,0);
 // Require a patch of unknown space, not a one-pixel sampling hole.
 for(int i=0;i<Size*Size;++i) if(_free[i]) {
  int unknown=0;
  for(int dy=-2;dy<=2;++dy)for(int dx=-2;dx<=2;++dx) {
   int x=i%Size+dx,y=i/Size+dy;
   if(x>=0&&x<Size&&y>=0&&y<Size&&!_seen[y*Size+x])++unknown;
  }
  frontier[i]=unknown>=6;
 }
 using Item=std::pair<double,int>;
 std::priority_queue<Item,std::vector<Item>,std::greater<Item>> q;
 std::vector<double> cost(Size*Size,Infinity);
 std::vector<int> parent(Size*Size,-1);
 cost[start]=0;q.push({0,start});int goal=-1;
 while(!q.empty()) {
  auto [d,i]=q.top();q.pop();if(d>cost[i]+1e-8)continue;
  Pose p=point(i);bool rejected=false;
  for(const auto &r:_rejected) if(time<r.second) {
   Pose old=point(r.first);if(std::hypot(p.x-old.x,p.y-old.y)<.8)rejected=true;
  }
  if((_goal>=0&&i==_goal)||(_goal<0&&frontier[i]&&!rejected&&std::hypot(p.x-pose.x,p.y-pose.y)>.8)) { goal=i;break; }
  for(int k=0;k<8;++k) {
   int x=i%Size+DX[k],y=i/Size+DY[k];if(x<0||y<0||x>=Size||y>=Size)continue;
   int n=y*Size+x;if(!_free[n])continue;
   if(k>=4&&(!_free[(i/Size)*Size+x]||!_free[y*Size+i%Size]))continue;
   double nd=d+Resolution*(k<4?1:1.41421356237)*(1+.12/std::max(.04,static_cast<double>(_distance[n])-radius));
   if(nd<cost[n]) { cost[n]=nd;parent[n]=i;q.push({nd,n}); }
  }
 }
 if(goal<0) { _goal=-1;_status="NO_REACHABLE_FRONTIER";return false; }
 if(_goal!=goal){_sweeping=false;_swept=0;_goal=goal;_progressTime=time;_bestDistance=Infinity;}
 for(int i=goal;i>=0;i=parent[i])_route.push_back(i);
 std::reverse(_route.begin(),_route.end());return true;
}
Command Navigation::protect(const Pose &pose,Command cmd,double clearance,const Settings *settings) const {
 const Settings defaults;const Settings &cfg=settings?*settings:defaults;
 const double radius=BodyRadius+clearance;
 // The vehicle is holonomic: keep lateral wall clearance while the camera
 // points at its target. Pure forward image servo can otherwise wedge at a corner.
 if(cmd.x>.01&&std::abs(cmd.y)<1e-8){
  double pushLeft=0,pushRight=0;
  for(const auto &b:_beams)if(std::isfinite(b.range)){
   double angle=wrap(_scanPose.yaw+b.angle-pose.yaw);
   if(b.range<cfg.lateralRange&&std::abs(std::sin(angle))>.15){
    double push=-std::sin(angle)*(cfg.lateralRange-b.range);
    pushLeft=std::max(pushLeft,push);
    pushRight=std::min(pushRight,push);
   }
  }
  // Sum opposing wall forces instead of selecting a winning side. The old
  // argmax switched discontinuously between +/-0.12 m/s at corridor centre.
  double lateral=pushLeft+pushRight;
  const double Deadband=cfg.lateralDeadband;
  lateral=std::copysign(std::max(0.,std::abs(lateral)-Deadband),lateral);
  cmd.y=std::clamp(cfg.lateralGain*lateral,-cfg.lateralLimit,cfg.lateralLimit);
 }
 for(int iteration=0;iteration<8;++iteration) {
  bool safe=true;
  for(const auto &b:_beams) if(std::isfinite(b.range)&&b.range>=.05) {
   double a=_scanPose.yaw+b.angle;
   double x=_scanPose.x+b.range*std::cos(a)-pose.x;
   double y=_scanPose.y+b.range*std::sin(a)-pose.y;
   double vx=cmd.x*std::cos(pose.yaw)-cmd.y*std::sin(pose.yaw);
   double vy=cmd.x*std::sin(pose.yaw)+cmd.y*std::cos(pose.yaw);
   double initial=std::hypot(x,y);
   // Permit an escape only if it increases existing insufficient clearance.
   for(double t=.1;t<=cfg.horizon+1e-6;t+=.1) {
    double future=std::hypot(x-vx*t,y-vy*t);
    if(future<radius&&(initial>=radius||future<initial-1e-5))safe=false;
   }
   if(initial<BodyRadius+.015)cmd.yaw=0;
  }
  if(safe)return cmd;
  cmd.x*=.5; // Preserve the lateral escape while reducing forward motion.
 }
 cmd.x=cmd.y=0;return cmd;
}
Command Navigation::step(const Pose &pose,double time,const Settings &s) {
 if(_goal>=0) {
  Pose g=point(_goal);double d=std::hypot(g.x-pose.x,g.y-pose.y);
  if(d<.30) {_goal=-1;_lastPlan=-100;}
  else if(d<_bestDistance-.10){_bestDistance=d;_progressTime=time;}
  else if(time-_progressTime>18) {
   _rejected.push_back({_goal,time+45});_goal=-1;_lastPlan=-100;
  }
 }
 if(time-_lastPlan>1) {
  bool ok=plan(pose,time,BodyRadius+s.clearance);
  if(!ok&&_goal<0&&_status!="CLEARANCE_RECOVERY")ok=plan(pose,time,BodyRadius+s.clearance);
  _lastPlan=time;
 }
 if(_route.empty()) {
  // Holonomic retreat from nearby obstacles, checked against the full ring.
  double vx=0,vy=0;
  for(const auto &b:_beams)if(std::isfinite(b.range)&&b.range<BodyRadius+s.clearance+.12) {
   vx-=std::cos(b.angle)*(BodyRadius+s.clearance+.12-b.range);
   vy-=std::sin(b.angle)*(BodyRadius+s.clearance+.12-b.range);
  }
  double length=std::hypot(vx,vy);
  if(length>.01){_status="CLEARANCE_RECOVERY";return protect(pose,{s.recoverySpeed*vx/length,s.recoverySpeed*vy/length,0},s.clearance,&s);}
  // A range map may be complete while the forward camera has not looked at
  // the target. Perform one bounded full camera sweep, never an endless spin.
  if(!_sweeping){_sweeping=true;_sweepYaw=pose.yaw;}
  _swept+=std::abs(wrap(pose.yaw-_sweepYaw));_sweepYaw=pose.yaw;
  if(_swept<2*3.141592653589793+.15){_status="CAMERA_SWEEP";return protect(pose,{0,0,std::min(s.sweepSpeed,s.turn)},s.clearance,&s);}
  _status="EXPLORED_NO_TARGET";
  return {};
 }
 size_t nearest=0;double best=Infinity;
 for(size_t i=0;i<_route.size();++i){Pose p=point(_route[i]);double d=std::hypot(p.x-pose.x,p.y-pose.y);if(d<best){best=d;nearest=i;}}
 int target=-1,start=cell(pose.x,pose.y);
 for(size_t i=nearest+1;i<_route.size();++i) {
  Pose p=point(_route[i]);double d=std::hypot(p.x-pose.x,p.y-pose.y);
  if(d>s.lookahead&&target>=0)break;
  if(line(start,_route[i]))target=_route[i];else break;
 }
 if(target<0){_lastPlan=-100;_status="REPLAN";return {};}
 Pose p=point(target);double error=wrap(std::atan2(p.y-pose.y,p.x-pose.x)-pose.yaw);
 Command cmd;
 cmd.yaw=std::clamp(s.headingGain*error,-s.turn,s.turn);
 if(std::abs(error)<.45)cmd.x=s.speed*std::cos(error);
 _status=std::abs(error)>.45?"ALIGN_PATH":"FOLLOW_PATH";
 Command safe=protect(pose,cmd,s.clearance,&s);
 if(cmd.x>.01&&safe.x<.01){_lastPlan=-100;_status="OBSTACLE_REPLAN";}
 return safe;
}
const std::string &Navigation::status() const{return _status;}
std::vector<signed char> Navigation::map() const {
 std::vector<signed char> out(Size*Size,-1);
 for(int i=0;i<Size*Size;++i)if(_seen[i])out[i]=_evidence[i]>.7?100:0;
 return out;
}
}
