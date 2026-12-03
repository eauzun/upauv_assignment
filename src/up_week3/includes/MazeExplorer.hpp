#ifndef MAZEEXPLORER_HPP
#define MAZEEXPLORER_HPP
#include "Navigation.hpp"
#include "TargetTracker.hpp"
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <deque>
#include <chrono>
#include <array>
class MazeExplorer: public rclcpp::Node {
public:
 MazeExplorer();
 // A ROS node owns live subscriptions/timers; duplicating these is undefined.
 MazeExplorer(const MazeExplorer &other)=delete;
 MazeExplorer &operator=(const MazeExplorer &other)=delete;
 ~MazeExplorer() override;
private:
 struct Sample { double time; navigation::Pose pose; };
 void odometry(const nav_msgs::msg::Odometry &msg);
 void scan(const sensor_msgs::msg::LaserScan &msg);
 void target(const vision_msgs::msg::Detection2DArray &msg);
 void processTargets();
 void control();
 void publishMap();
 void diagnostics();
 void status(const std::string &text);
 rcl_interfaces::msg::SetParametersResult validate(const std::vector<rclcpp::Parameter> &parameters);
 double param(const std::string &name) const;
 navigation::Settings navigationSettings() const;
 double seconds() const;
 bool track(navigation::Command &command,double time);
 navigation::Navigation _navigation;
 navigation::TargetTracker _tracker;
 navigation::Pose _pose;
 std::deque<Sample> _history;
 std::deque<vision_msgs::msg::Detection2DArray> _pendingTargets;
 std::string _targetReason="no detection callback";
 double _targetCallbackTime=-1e9,_targetStamp=-1e9;
 nav_msgs::msg::Path _path;
 double _odomTime=-1e9,_scanTime=-1e9;
 double _mapTime=-1e9;
 double _front=0,_frontTime=-1e9,_bottom=0,_bottomTime=-1e9;
 bool _complete=false;
 std::string _state;
 std::string _scanReason="no scan callback";
 double _receivedScanTime=-1e9;
 std::chrono::steady_clock::time_point _odomWall{},_scanWall{};
 rclcpp::TimerBase::SharedPtr _diagnosticTimer;
 rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr _odomSub;
 rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr _scanSub;
 rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr _frontSub,_bottomSub;
 rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr _targetSub;
 rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr _commandPub;
 rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr _pathPub;
 rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr _mapPub;
 rclcpp::Publisher<std_msgs::msg::String>::SharedPtr _statePub;
 rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr _completePub;
 rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr _parameterCallback;
 rclcpp::TimerBase::SharedPtr _timer;
};
#endif
