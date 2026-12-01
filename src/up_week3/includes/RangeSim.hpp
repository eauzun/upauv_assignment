#ifndef RANGESIM_HPP
# define RANGESIM_HPP

# include <memory>
# include <string>
# include <vector>
# include "rclcpp/rclcpp.hpp"
# include "sensor_msgs/msg/laser_scan.hpp"
# include "sensor_msgs/msg/range.hpp"

class RangeSim : public rclcpp::Node
{
	public:
		RangeSim(void);
		RangeSim(RangeSim const &src);
		RangeSim	&operator=(RangeSim const &rhs);
		~RangeSim(void);

	private:
		void	connect(void);
		void	onScan(size_t idx, sensor_msgs::msg::LaserScan::SharedPtr scan);

		std::vector<std::string>	_names;
		std::vector<rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr>	_subs;
		std::vector<rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr>	_pubs;
};

#endif
