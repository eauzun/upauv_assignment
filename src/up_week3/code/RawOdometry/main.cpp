#include "RawOdometry.hpp"

int	main(int argc, char **argv)
{
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<RawOdometry>());
	rclcpp::shutdown();
	return (0);
}
