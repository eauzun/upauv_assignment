#include "DvlSim.hpp"

#include <cmath>
#include "rclcpp/create_timer.hpp"

DvlSim::DvlSim(void) : rclcpp::Node("dvl_sim"), _noise(0.0, 1.0)
{
	this->declareParams();
	this->readParams();
	this->connect();
}

DvlSim::DvlSim(DvlSim const &src)
	: rclcpp::Node(std::string(src.get_name()) + "_copy"), _noise(0.0, 1.0)
{
	this->declareParams();
	this->copyData(src);
	this->connect();
}

DvlSim	&DvlSim::operator=(DvlSim const &rhs)
{
	if (this != &rhs)
	{
		this->copyData(rhs);
		this->connect();
	}
	return (*this);
}

DvlSim::~DvlSim(void)
{
}

void	DvlSim::declareParams(void)
{
	this->declare_parameter("cmd_vel_topic", std::string("/cmd_vel"));
	this->declare_parameter("rate", 10.0);
	this->declare_parameter("noise_stddev", 0.01);
	this->declare_parameter("bias_x", 0.005);
	this->declare_parameter("bias_y", -0.003);
	this->declare_parameter("enabled", true);
	this->declare_parameter("seed", static_cast<int64_t>(0));
}

void	DvlSim::readParams(void)
{
	double	rate;
	int64_t	seed;

	this->_topic = this->get_parameter("cmd_vel_topic").as_string();
	rate = this->get_parameter("rate").as_double();
	if (!std::isfinite(rate) || rate <= 0.0)
		rate = 10.0;
	this->_period = 1.0 / rate;
	this->_sigma = this->get_parameter("noise_stddev").as_double();
	this->_biasX = this->get_parameter("bias_x").as_double();
	this->_biasY = this->get_parameter("bias_y").as_double();
	seed = this->get_parameter("seed").as_int();
	if (seed == 0)
	{
		std::random_device	rd;

		this->_gen.seed(rd());
	}
	else
		this->_gen.seed(static_cast<unsigned int>(seed));
	this->_commandX = 0.0;
	this->_commandY = 0.0;
	this->_wasEnabled = true;
}

void	DvlSim::copyData(DvlSim const &src)
{
	this->_gen = src._gen;
	this->_noise = src._noise;
	this->_topic = src._topic;
	this->_period = src._period;
	this->_sigma = src._sigma;
	this->_biasX = src._biasX;
	this->_biasY = src._biasY;
	this->_commandX = src._commandX;
	this->_commandY = src._commandY;
	this->_wasEnabled = src._wasEnabled;
}

void	DvlSim::connect(void)
{
	this->_pub = this->create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
		"/dvl/velocity", 10);
	this->_sub = this->create_subscription<geometry_msgs::msg::Twist>(
		this->_topic, 10, std::bind(&DvlSim::onCommand, this, std::placeholders::_1));
	this->_timer = rclcpp::create_timer(this->get_node_base_interface(),
		this->get_node_timers_interface(), this->get_clock(),
		rclcpp::Duration::from_seconds(this->_period),
		std::bind(&DvlSim::publishVelocity, this));
	RCLCPP_INFO(this->get_logger(),
		"dvl_sim: %.1f Hz, sigma %.4f m/s, bias (%.4f, %.4f) m/s",
		1.0 / this->_period, this->_sigma, this->_biasX, this->_biasY);
}

void	DvlSim::onCommand(const geometry_msgs::msg::Twist &msg)
{
	// Match Gazebo VelocityControl, which holds the last command.
	this->_commandX = msg.linear.x;
	this->_commandY = msg.linear.y;
}

void	DvlSim::publishVelocity(void)
{
	geometry_msgs::msg::TwistWithCovarianceStamped	out;
	bool	enabled;

	enabled = this->get_parameter("enabled").as_bool();
	if (enabled != this->_wasEnabled)
	{
		if (enabled)
			RCLCPP_WARN(this->get_logger(), "DVL publishing resumed");
		else
			RCLCPP_WARN(this->get_logger(), "DVL publishing disabled (enabled=false)");
		this->_wasEnabled = enabled;
	}
	if (!enabled)
		return ;
	out.header.stamp = this->now();
	out.header.frame_id = "base_link";
	out.twist.twist.linear.x = this->_commandX + this->_biasX
		+ this->_sigma * this->_noise(this->_gen);
	out.twist.twist.linear.y = this->_commandY + this->_biasY
		+ this->_sigma * this->_noise(this->_gen);
	out.twist.covariance[0] = this->_sigma * this->_sigma;
	out.twist.covariance[7] = this->_sigma * this->_sigma;
	out.twist.covariance[14] = 1e6;
	out.twist.covariance[21] = 1e6;
	out.twist.covariance[28] = 1e6;
	out.twist.covariance[35] = 1e6;
	this->_pub->publish(out);
}
