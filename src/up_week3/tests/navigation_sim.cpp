#include "Navigation.hpp"
#include <fstream>
#include <iostream>
#include <random>
#include <limits>
#include <cmath>
#include <cassert>
#include <algorithm>
using namespace navigation;
struct Box{double x,y,hx,hy;};
double ray(const Pose&p,double a,const std::vector<Box>&boxes) {
 double best=8;
 for(auto b:boxes){double lo=0,hi=8;double o[2]={p.x,p.y},d[2]={std::cos(a),std::sin(a)},mn[2]={b.x-b.hx,b.y-b.hy},mx[2]={b.x+b.hx,b.y+b.hy};
 for(int k=0;k<2;++k){if(std::abs(d[k])<1e-9){if(o[k]<mn[k]||o[k]>mx[k])hi=-1;}else{double x=(mn[k]-o[k])/d[k],y=(mx[k]-o[k])/d[k];if(x>y)std::swap(x,y);lo=std::max(lo,x);hi=std::min(hi,y);}}
 if(hi>=lo&&hi>=0)best=std::min(best,lo);
 }return best;
}
int main(int argc,char**argv){
 if(argc<3)return 2;
 std::ifstream in(argv[1]);double tx,ty;in>>tx>>ty;
 std::vector<Box> boxes;Box b;while(in>>b.x>>b.y>>b.hx>>b.hy)boxes.push_back(b);
 int seed=std::stoi(argv[2]);std::mt19937 rng(seed);std::normal_distribution<double> noise(0,.01);
 Pose p{-5+.04*(seed%3-1),-5+.03*(seed%3-1),(seed%2?1:-1)*.15}; Navigation nav;Settings settings;
 Navigation copied(nav);copied=nav; // OCF value semantics smoke test.
 int stalled=0;double hold=0;double path=0;std::string state;
 for(int tick=0;tick<6000;++tick){double t=tick*.1;
  if(tick%2==0){std::vector<Beam> beams;for(int i=0;i<360;++i){double a=-M_PI+i*2*M_PI/360.;double r=ray(p,p.yaw+a,boxes);beams.push_back({a,r>=8?std::numeric_limits<double>::infinity():std::max(.05,r+noise(rng))});}nav.observe(p,beams,8);}
  Command c=nav.step(p,t,settings);
  double visibleBearing=wrap(std::atan2(ty-p.y,tx-p.x)-p.yaw);
  double visibleDistance=std::hypot(tx-p.x,ty-p.y);
  bool visible=visibleDistance<7&&std::abs(visibleBearing)<.60&&ray(p,std::atan2(ty-p.y,tx-p.x),boxes)>visibleDistance-.15;
  if(visible){
   double x=-std::tan(visibleBearing)/std::tan(1.22/2);
   c={};c.yaw=std::clamp(-.65*x,-.6,.6);
   if(std::abs(x)<.08){
    double distance=visibleDistance-.265;
    if(std::abs(distance-1)<.2){c={};hold+=.1;}
    else{hold=0;c.x=std::clamp(.3*(distance-1),-.08,.12);}
   }else hold=0;
   c=nav.protect(p,c,.10);
  }else hold=0;
  double dx=(c.x*std::cos(p.yaw)-c.y*std::sin(p.yaw))*.1,dy=(c.x*std::sin(p.yaw)+c.y*std::cos(p.yaw))*.1;
  p.x+=dx;p.y+=dy;p.yaw=wrap(p.yaw+c.yaw*.1);path+=std::hypot(dx,dy);
  for(auto wall:boxes){double x=std::max(0.,std::abs(p.x-wall.x)-wall.hx),y=std::max(0.,std::abs(p.y-wall.y)-wall.hy);if(std::hypot(x,y)<.358){std::cout<<"COLLISION "<<t<<" "<<p.x<<" "<<p.y<<"\n";return 1;}}
  if(hold>=5){std::cout<<"MISSION_COMPLETE time="<<t<<" path="<<path<<" pose="<<p.x<<","<<p.y<<"\n";return 0;}
  if(nav.status()!=state){state=nav.status();if(state!="FOLLOW_PATH"&&state!="ALIGN_PATH")std::cerr<<t<<" "<<state<<" "<<p.x<<","<<p.y<<"\n";}
  if(std::hypot(dx,dy)<.0001&&std::abs(c.yaw)<.001)++stalled;else stalled=0;
  if(stalled>300){std::cout<<"STALLED "<<t<<" "<<state<<" pose="<<p.x<<","<<p.y<<"\n";return 1;}
 }
 std::cout<<"TIMEOUT path="<<path<<" pose="<<p.x<<","<<p.y<<"\n";return 1;
}
