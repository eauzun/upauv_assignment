#include "MazeExplorer.hpp"
int main(int argc,char **argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<MazeExplorer>());rclcpp::shutdown();return 0;}
