#include "MazeExplorer.hpp"
#include <algorithm>
#include <cmath>
#include <chrono>
#include <stdexcept>
#include <sstream>
#include <iomanip>
namespace {
struct Parameter { const char *name;double value,low,high; };
const Parameter Parameters[]={
 {"forward_speed",.28,.01,.4},{"turn_speed",.6,.05,1.},
 {"safety_distance",.10,.05,.25},{"input_timeout",.5,.15,2.},
 {"lookahead",.45,.25,.8},{"heading_kp",1.8,.1,4.},
 {"target_kp",.65,.1,2.},{"target_distance",1.,.8,1.2},
 {"distance_tolerance",.20,.05,.25},{"center_tolerance",.08,.02,.1},
 {"hold_duration",5.,5.,20.},{"target_timeout",1.5,.2,2.},
 {"bottom_clearance",.30,.1,.7},{"reacquire_timeout",8.,1.,20.},
 {"lateral_gain",.6,0.,2.},{"lateral_limit",.12,.01,.2},{"lateral_range",1.,.5,1.5},
 {"lateral_deadband",.02,0.,.1},{"safety_horizon",.6,.2,1.5},{"recovery_speed",.06,.01,.12},
 {"sweep_speed",.4,.05,.6},{"approach_gain",.3,.05,1.},{"approach_speed",.12,.01,.2},
 {"reverse_speed",.08,.01,.12},{"search_amplitude",.4,.1,.7},{"search_frequency",1.4,.2,2.},
 {"search_gain",1.5,.1,3.},{"search_speed",.3,.05,.5}
};
double stamp(const builtin_interfaces::msg::Time &time){return time.sec+time.nanosec*1e-9;}
}
MazeExplorer::MazeExplorer():rclcpp::Node("maze_explorer") {
 for(const auto &p:Parameters){
  double value=declare_parameter<double>(p.name,p.value);
  if(!std::isfinite(value)||value<p.low||value>p.high)throw std::invalid_argument(p.name);
 }
 _parameterCallback=add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>&p){return validate(p);});
 _commandPub=create_publisher<geometry_msgs::msg::Twist>("/cmd_vel",10);
 _pathPub=create_publisher<nav_msgs::msg::Path>("/explorer/path",1);
 _mapPub=create_publisher<nav_msgs::msg::OccupancyGrid>("/map",rclcpp::QoS(1).transient_local());
 _statePub=create_publisher<std_msgs::msg::String>("/explorer/status",rclcpp::QoS(1).transient_local());
 _completePub=create_publisher<std_msgs::msg::Bool>("/mission/complete",rclcpp::QoS(1).transient_local());
 _completePub->publish(std_msgs::msg::Bool{});
 _odomSub=create_subscription<nav_msgs::msg::Odometry>("/odometry/filtered",10,[this](const nav_msgs::msg::Odometry &m){odometry(m);});
 _scanSub=create_subscription<sensor_msgs::msg::LaserScan>("/navigation/scan",rclcpp::SensorDataQoS(),[this](const sensor_msgs::msg::LaserScan &m){scan(m);});
 _frontSub=create_subscription<sensor_msgs::msg::Range>("/acoustic/front_range",rclcpp::SensorDataQoS(),[this](const sensor_msgs::msg::Range &m){_front=m.range;_frontTime=stamp(m.header.stamp);});
 _bottomSub=create_subscription<sensor_msgs::msg::Range>("/acoustic/bottom_range",rclcpp::SensorDataQoS(),[this](const sensor_msgs::msg::Range &m){_bottom=m.range;_bottomTime=stamp(m.header.stamp);});
 _targetSub=create_subscription<vision_msgs::msg::Detection2DArray>("/vision/detections",rclcpp::QoS(10).reliable(),[this](const vision_msgs::msg::Detection2DArray &m){target(m);});
 _timer=create_wall_timer(std::chrono::milliseconds(50),[this](){control();});
 _diagnosticTimer=create_wall_timer(std::chrono::seconds(1),[this](){diagnostics();});
 status("WAIT_SENSORS");
}
MazeExplorer::~MazeExplorer()=default;
double MazeExplorer::seconds()const{return now().seconds();}
double MazeExplorer::param(const std::string &name)const{return get_parameter(name).as_double();}
rcl_interfaces::msg::SetParametersResult MazeExplorer::validate(const std::vector<rclcpp::Parameter>& values){
 rcl_interfaces::msg::SetParametersResult out;out.successful=true;
 for(const auto &value:values)for(const auto &p:Parameters)if(value.get_name()==p.name){
  if(value.get_type()!=rclcpp::ParameterType::PARAMETER_DOUBLE||!std::isfinite(value.as_double())||value.as_double()<p.low||value.as_double()>p.high){
   out.successful=false;out.reason=std::string(p.name)+": invalid type or outside allowed range";return out;
  }
 }
 return out;
}
void MazeExplorer::status(const std::string &text){
 if(text==_state)return;
 _state=text;std_msgs::msg::String msg;msg.data=text;_statePub->publish(msg);RCLCPP_INFO(get_logger(),"%s",text.c_str());
}
void MazeExplorer::odometry(const nav_msgs::msg::Odometry &m){
 double t=stamp(m.header.stamp);
 if(t==_odomTime)return; // A wall timer can republish frozen simulation stamps.
 _odomWall=std::chrono::steady_clock::now();
 if(t<_odomTime){_navigation=navigation::Navigation();_tracker=navigation::TargetTracker();_history.clear();_pendingTargets.clear();_path.poses.clear();_scanTime=-1e9;_mapTime=-1e9;_frontTime=-1e9;_bottomTime=-1e9;_complete=false;std_msgs::msg::Bool reset;_completePub->publish(reset);}
 const auto &q=m.pose.pose.orientation;
 _pose={m.pose.pose.position.x,m.pose.pose.position.y,std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))};
 _odomTime=t;_history.push_back({t,_pose});while(!_history.empty()&&t-_history.front().time>2)_history.pop_front();
 processTargets();
 bool append=_path.poses.empty();
 if(!append){const auto&p=_path.poses.back().pose.position;append=std::hypot(_pose.x-p.x,_pose.y-p.y)>.1;}
 if(append){geometry_msgs::msg::PoseStamped p;p.header=m.header;p.pose=m.pose.pose;_path.header=m.header;_path.poses.push_back(p);_pathPub->publish(_path);}
}
void MazeExplorer::scan(const sensor_msgs::msg::LaserScan &m){
 _receivedScanTime=seconds();
 if(_history.empty()){_scanReason="waiting for odometry history";return;}
 if(m.ranges.empty()||m.range_max<=m.range_min){_scanReason="invalid scan metadata";return;}
 double t=stamp(m.header.stamp);auto sample=std::min_element(_history.begin(),_history.end(),[t](const Sample&a,const Sample&b){return std::abs(a.time-t)<std::abs(b.time-t);});
 if(std::abs(sample->time-t)>.10){
  _scanReason="stamp mismatch scan="+std::to_string(t)+" nearest_odom="+std::to_string(sample->time);return;
 }
 std::vector<navigation::Beam> beams;int valid=0;
 for(size_t i=0;i<m.ranges.size();++i){double r=m.ranges[i];if(std::isnan(r)||r<m.range_min)continue;++valid;beams.push_back({m.angle_min+i*m.angle_increment,r});}
 // Reject partial/corrupt rings: they cannot establish surrounding clearance.
 if(valid<static_cast<int>(m.ranges.size()*.9)){
  _scanReason="valid beams="+std::to_string(valid)+"/"+std::to_string(m.ranges.size());return;
 }
 _scanReason="accepted";
 if(t<=_scanTime)return;
 _navigation.observe(sample->pose,beams,m.range_max);_scanTime=t;
 _scanWall=std::chrono::steady_clock::now();
}
void MazeExplorer::target(const vision_msgs::msg::Detection2DArray &m){
 _targetCallbackTime=seconds();_targetStamp=stamp(m.header.stamp);
 _pendingTargets.push_back(m);
 while(_pendingTargets.size()>20)_pendingTargets.pop_front();
 processTargets();
}
void MazeExplorer::processTargets(){
 if(_history.empty()){_targetReason="waiting for odometry";return;}
 while(!_pendingTargets.empty()){
  const auto &m=_pendingTargets.front();double t=stamp(m.header.stamp);
  // ROS callbacks for the image and matching odometry can arrive out of order.
  // Wait for that odometry instead of silently discarding a valid detection.
  if(t>_odomTime){_targetReason="waiting for matching odometry";return;}
  auto sample=std::min_element(_history.begin(),_history.end(),[t](const Sample&a,const Sample&b){return std::abs(a.time-t)<std::abs(b.time-t);});
  if(std::abs(sample->time-t)>.10){
   _targetReason="stamp mismatch gap="+std::to_string(std::abs(sample->time-t));
  }else if(m.detections.empty()){
   _tracker.missing();_targetReason="empty detection";
  }else{
   const auto &b=m.detections.front().bbox;
   if(!std::isfinite(b.center.position.x)||!std::isfinite(b.size_y)||b.size_y<=0){
    _tracker.missing();_targetReason="invalid bounding box";
   }else{
    double x=(b.center.position.x-320.)/320.;
    double distance=.48*(320./std::tan(1.22/2))/b.size_y;
    _tracker.observe(x,distance,t,sample->pose.yaw);_targetReason="accepted";
   }
  }
  _pendingTargets.pop_front();
 }
}
navigation::Settings MazeExplorer::navigationSettings()const{
 navigation::Settings s;s.speed=param("forward_speed");s.turn=param("turn_speed");s.clearance=param("safety_distance");s.lookahead=param("lookahead");s.headingGain=param("heading_kp");
 s.lateralGain=param("lateral_gain");s.lateralLimit=param("lateral_limit");s.lateralRange=param("lateral_range");s.lateralDeadband=param("lateral_deadband");
 s.horizon=param("safety_horizon");s.recoverySpeed=param("recovery_speed");s.sweepSpeed=param("sweep_speed");return s;
}
bool MazeExplorer::track(navigation::Command &cmd,double t){
 navigation::TargetSettings s;
 s.kp=param("target_kp");s.turn=param("turn_speed");s.distance=param("target_distance");
 s.tolerance=param("distance_tolerance");s.center=param("center_tolerance");s.hold=param("hold_duration");
 s.timeout=param("target_timeout");s.reacquire=param("reacquire_timeout");
 s.approachGain=param("approach_gain");s.forward=param("approach_speed");s.reverse=param("reverse_speed");
 s.searchAmplitude=param("search_amplitude");s.searchFrequency=param("search_frequency");s.searchGain=param("search_gain");s.searchSpeed=param("search_speed");
 auto out=_tracker.step(t,_pose.yaw,_front,t>=_frontTime&&t-_frontTime<param("input_timeout"),s);
 if(!out.handled)return false;
 cmd=out.command;status(out.state);
 if(out.complete&&!_complete){_complete=true;std_msgs::msg::Bool m;m.data=true;_completePub->publish(m);}
 return true;
}
void MazeExplorer::publishMap(){
 nav_msgs::msg::OccupancyGrid m;m.header.frame_id="odom";m.header.stamp=now();
 m.info.resolution=navigation::Navigation::Resolution;m.info.width=m.info.height=navigation::Navigation::Size;
 m.info.origin.position.x=m.info.origin.position.y=-navigation::Navigation::Size*navigation::Navigation::Resolution/2;
 m.info.origin.orientation.w=1.;m.data=_navigation.map();_mapPub->publish(m);
}
void MazeExplorer::control(){
 navigation::Command cmd;double t=seconds(),timeout=param("input_timeout");
 if(_complete){_commandPub->publish(geometry_msgs::msg::Twist{});return;}
 double odomWallAge=std::chrono::duration<double>(std::chrono::steady_clock::now()-_odomWall).count();
 double scanWallAge=std::chrono::duration<double>(std::chrono::steady_clock::now()-_scanWall).count();
 if(odomWallAge>std::max(2.,timeout)||scanWallAge>std::max(2.,timeout)){
  _tracker.interrupt();status("WAIT_CLOCK_OR_SENSOR_PROGRESS");
 }else if(t-_odomTime>timeout||t-_scanTime>timeout||t<_odomTime||t<_scanTime||t-_bottomTime>timeout||!std::isfinite(_bottom)||_bottom<param("bottom_clearance")){
  _tracker.interrupt();status("WAIT_SENSORS_OR_BOTTOM_CLEARANCE");
 }else{
  if(!track(cmd,t)){
   navigation::Settings s=navigationSettings();
   cmd=_navigation.step(_pose,t,s);status(_navigation.status());
  }
  const auto safety=navigationSettings();
  cmd=_navigation.protect(_pose,cmd,param("safety_distance"),&safety);
  if(t-_mapTime>1){publishMap();_mapTime=t;}
 }
 geometry_msgs::msg::Twist m;m.linear.x=cmd.x;m.linear.y=cmd.y;m.angular.z=cmd.yaw;_commandPub->publish(m);
}

void MazeExplorer::diagnostics(){
 double t=seconds();
 std::ostringstream out;out<<std::fixed<<std::setprecision(3)
  <<_state<<" | sim_time="<<t
  <<" odom_age="<<(t-_odomTime)
  <<" accepted_scan_age="<<(t-_scanTime)
  <<" scan_callback_age="<<(t-_receivedScanTime)
  <<" bottom="<<_bottom<<" bottom_age="<<(t-_bottomTime)
  <<" scan_wall_age="<<std::chrono::duration<double>(std::chrono::steady_clock::now()-_scanWall).count()
  <<" scan="<<_scanReason
  <<" front="<<_front<<" front_age="<<(t-_frontTime)
  <<_tracker.diagnostics(t)
  <<" detection_callback_age="<<(t-_targetCallbackTime)
  <<" detection_stamp_age="<<(t-_targetStamp)<<" detection="<<_targetReason;
 std_msgs::msg::String m;m.data=out.str();_statePub->publish(m);
 RCLCPP_INFO(get_logger(),"%s",m.data.c_str());
}
