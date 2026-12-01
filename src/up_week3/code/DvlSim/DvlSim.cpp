#include "DvlSim.hpp"

#include <cmath>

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
	this->declare_parameter("ground_truth_topic", std::string("/ground_truth/odom"));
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

	this->_topic = this->get_parameter("ground_truth_topic").as_string();
	rate = this->get_parameter("rate").as_double();
	if (rate <= 0.0)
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
	this->_prevX = 0.0;
	this->_prevY = 0.0;
	this->_prevT = 0.0;
	this->_havePrev = false;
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
	this->_prevX = src._prevX;
	this->_prevY = src._prevY;
	this->_prevT = src._prevT;
	this->_havePrev = src._havePrev;
	this->_wasEnabled = src._wasEnabled;
}

void	DvlSim::connect(void)
{
	this->_pub = this->create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
		"/dvl/velocity", 10);
	this->_sub = this->create_subscription<nav_msgs::msg::Odometry>(
		this->_topic, 10, std::bind(&DvlSim::onTruth, this, std::placeholders::_1));
	RCLCPP_INFO(this->get_logger(),
		"dvl_sim: %.1f Hz, sigma %.4f m/s, bias (%.4f, %.4f) m/s",
		1.0 / this->_period, this->_sigma, this->_biasX, this->_biasY);
}

void	DvlSim::onTruth(nav_msgs::msg::Odometry::SharedPtr msg)
{
	geometry_msgs::msg::TwistWithCovarianceStamped	out;
	double	t;
	double	dt;
	double	yaw;
	double	vxw;
	double	vyw;
	double	vxb;
	double	vyb;
	bool	enabled;

	t = rclcpp::Time(msg->header.stamp).seconds();
	if (!this->_havePrev)
	{
		this->_prevX = msg->pose.pose.position.x;
		this->_prevY = msg->pose.pose.position.y;
		this->_prevT = t;
		this->_havePrev = true;
		return ;
	}
	dt = t - this->_prevT;
	if (dt < this->_period)
		return ;
	vxw = (msg->pose.pose.position.x - this->_prevX) / dt;
	vyw = (msg->pose.pose.position.y - this->_prevY) / dt;
	this->_prevX = msg->pose.pose.position.x;
	this->_prevY = msg->pose.pose.position.y;
	this->_prevT = t;
	enabled = this->get_parameter("enabled").as_bool();
	if (enabled != this->_wasEnabled)
	{
		if (enabled)
			RCLCPP_WARN(this->get_logger(), "DVL geri geldi");
		else
			RCLCPP_WARN(this->get_logger(), "DVL kesildi (enabled=false)");
		this->_wasEnabled = enabled;
	}
	if (!enabled)
		return ;
	yaw = std::atan2(
		2.0 * (msg->pose.pose.orientation.w * msg->pose.pose.orientation.z
			+ msg->pose.pose.orientation.x * msg->pose.pose.orientation.y),
		1.0 - 2.0 * (msg->pose.pose.orientation.y * msg->pose.pose.orientation.y
			+ msg->pose.pose.orientation.z * msg->pose.pose.orientation.z));
	vxb = std::cos(yaw) * vxw + std::sin(yaw) * vyw;
	vyb = -std::sin(yaw) * vxw + std::cos(yaw) * vyw;
	out.header.stamp = msg->header.stamp;
	out.header.frame_id = "base_link";
	out.twist.twist.linear.x = vxb + this->_biasX + this->_sigma * this->_noise(this->_gen);
	out.twist.twist.linear.y = vyb + this->_biasY + this->_sigma * this->_noise(this->_gen);
	out.twist.twist.linear.z = 0.0;
	out.twist.covariance[0] = this->_sigma * this->_sigma;
	out.twist.covariance[7] = this->_sigma * this->_sigma;
	out.twist.covariance[14] = 1e6;
	out.twist.covariance[21] = 1e6;
	out.twist.covariance[28] = 1e6;
	out.twist.covariance[35] = 1e6;
	this->_pub->publish(out);
}
