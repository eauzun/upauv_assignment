#include "RangeSim.hpp"

#include <cmath>
#include <limits>

RangeSim::RangeSim(void) : rclcpp::Node("range_sim")
{
	this->declare_parameter("sensors",
		std::vector<std::string>{"front", "left", "right", "bottom"});
	this->_names = this->get_parameter("sensors").as_string_array();
	this->connect();
}

RangeSim::RangeSim(RangeSim const &src)
	: rclcpp::Node(std::string(src.get_name()) + "_copy")
{
	this->_names = src._names;
	this->connect();
}

RangeSim	&RangeSim::operator=(RangeSim const &rhs)
{
	if (this != &rhs)
	{
		this->_names = rhs._names;
		this->connect();
	}
	return (*this);
}

RangeSim::~RangeSim(void)
{
}

void	RangeSim::connect(void)
{
	size_t	i;

	this->_subs.clear();
	this->_pubs.clear();
	i = 0;
	while (i < this->_names.size())
	{
		std::string	name = this->_names[i];

		this->_pubs.push_back(this->create_publisher<sensor_msgs::msg::Range>(
			"/acoustic/" + name + "_range", 10));
		this->_subs.push_back(this->create_subscription<sensor_msgs::msg::LaserScan>(
			"/acoustic/" + name, rclcpp::SensorDataQoS(),
			[this, i](sensor_msgs::msg::LaserScan::SharedPtr scan)
			{
				this->onScan(i, scan);
			}));
		i++;
	}
	RCLCPP_INFO(this->get_logger(), "range_sim: %zu acoustic sensors", this->_names.size());
}

void	RangeSim::onScan(size_t idx, sensor_msgs::msg::LaserScan::SharedPtr scan)
{
	sensor_msgs::msg::Range	out;
	float					best;
	float					r;
	size_t					i;

	best = std::numeric_limits<float>::infinity();
	i = 0;
	while (i < scan->ranges.size())
	{
		r = scan->ranges[i];
		if (std::isfinite(r) && r >= scan->range_min && r <= scan->range_max && r < best)
			best = r;
		i++;
	}
	out.header = scan->header;
	out.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
	out.field_of_view = scan->angle_max - scan->angle_min;
	out.min_range = scan->range_min;
	out.max_range = scan->range_max;
	out.range = best;
	this->_pubs[idx]->publish(out);
}
