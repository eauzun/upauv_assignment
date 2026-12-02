#include "Navigation.hpp"
#include <cassert>
#include <cmath>
#include <limits>
#include <iostream>
using namespace navigation;
int main(){
 Navigation nav;Pose pose;Command forward{.25,0,0};
 // Equal walls: no lateral command. Small noise must not trigger a full-speed switch.
 for(int i=-10;i<=10;++i){
  double noise=i*.001;
  nav.observe(pose,{{1.57079632679,.65+noise},{-1.57079632679,.65-noise}},8);
  Command cmd=nav.protect(pose,forward,.1);
  assert(std::abs(cmd.y)<.001);
 }
 // Keep corner avoidance: obstacle on the front-right produces a leftward bias.
 nav.observe(pose,{{-.8,.7},{1.57079632679,2.0}},8);
 Command corner=nav.protect(pose,forward,.1);
 assert(corner.y>.05);
 // Body-safety gate must still stop advance towards a close frontal wall.
 nav.observe(pose,{{0,.47}},8);
 Command stopped=nav.protect(pose,forward,.1);
 assert(stopped.x<forward.x);
 std::cout<<"Lateral noise, corner avoidance and frontal safety tests passed\n";
}
