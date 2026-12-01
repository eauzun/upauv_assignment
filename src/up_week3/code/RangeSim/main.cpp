#include "RangeSim.hpp"

int	main(int argc, char **argv)
{
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<RangeSim>());
	rclcpp::shutdown();
	return (0);
}
