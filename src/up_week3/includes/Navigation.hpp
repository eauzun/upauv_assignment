#ifndef NAVIGATION_HPP
#define NAVIGATION_HPP
#include <vector>
#include <string>
#include <utility>
namespace navigation {
struct Pose { double x=0, y=0, yaw=0; };
struct Command { double x=0, y=0, yaw=0; };
struct Beam { double angle=0, range=0; };
struct Settings {
 double speed=.28, turn=.6, clearance=.10, lookahead=.45, headingGain=1.8;
 double lateralGain=.6,lateralLimit=.12,lateralRange=1.,lateralDeadband=.02,horizon=.6,recoverySpeed=.06,sweepSpeed=.4;
};
class Navigation {
public:
 Navigation();
 Navigation(const Navigation &other);
 Navigation &operator=(const Navigation &other);
 ~Navigation();
 void observe(const Pose &pose, const std::vector<Beam> &beams, double maximum);
 Command step(const Pose &pose, double time, const Settings &settings);
 Command protect(const Pose &pose, Command command, double clearance,const Settings *settings=nullptr) const;
 const std::string &status() const;
 std::vector<signed char> map() const;
 static constexpr int Size=320;
 static constexpr double Resolution=.125;
private:
 int cell(double x, double y) const;
 Pose point(int index) const;
 bool line(int a, int b) const;
 bool plan(const Pose &pose, double time, double radius);
 void buildClearance(double radius);
 std::vector<float> _evidence, _distance;
 std::vector<unsigned char> _seen, _free;
 std::vector<int> _route;
 std::vector<std::pair<int,double>> _rejected;
 std::vector<Beam> _beams;
 Pose _scanPose;
 int _goal;
 double _lastPlan, _progressTime, _bestDistance;
 double _sweepYaw=0,_swept=0;
 bool _sweeping=false;
 std::string _status;
};
double wrap(double angle);
}
#endif
