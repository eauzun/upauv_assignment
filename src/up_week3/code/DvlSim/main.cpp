#include "DvlSim.hpp"

int	main(int argc, char **argv)
{
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<DvlSim>());
	rclcpp::shutdown();
	return (0);
}
