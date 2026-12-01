#include "RawOdometry.hpp"

#include <cmath>

RawOdometry::RawOdometry(void) : rclcpp::Node("raw_odometry")
{
	this->declareParams();
	this->readParams();
	this->connect();
}

RawOdometry::RawOdometry(RawOdometry const &src)
	: rclcpp::Node(std::string(src.get_name()) + "_copy")
{
	this->declareParams();
	this->copyData(src);
	this->connect();
}

RawOdometry	&RawOdometry::operator=(RawOdometry const &rhs)
{
	if (this != &rhs)
	{
		this->copyData(rhs);
		this->connect();
	}
	return (*this);
}

RawOdometry::~RawOdometry(void)
{
}

void	RawOdometry::declareParams(void)
{
	this->declare_parameter("dvl_timeout", 2.0);
}

void	RawOdometry::readParams(void)
{
	this->_timeout = this->get_parameter("dvl_timeout").as_double();
	this->_x = 0.0;
	this->_y = 0.0;
	this->_yaw = 0.0;
	this->_vx = 0.0;
	this->_vy = 0.0;
	this->_dvlT = 0.0;
	this->_lastT = 0.0;
	this->_haveDvl = false;
	this->_haveImu = false;
	this->_dvlOk = true;
}

void	RawOdometry::copyData(RawOdometry const &src)
{
	this->_x = src._x;
	this->_y = src._y;
	this->_yaw = src._yaw;
	this->_vx = src._vx;
	this->_vy = src._vy;
	this->_dvlT = src._dvlT;
	this->_lastT = src._lastT;
	this->_timeout = src._timeout;
	this->_haveDvl = src._haveDvl;
	this->_haveImu = src._haveImu;
	this->_dvlOk = src._dvlOk;
}

void	RawOdometry::connect(void)
{
	this->_pub = this->create_publisher<nav_msgs::msg::Odometry>("/odometry/raw", 10);
	this->_imuSub = this->create_subscription<sensor_msgs::msg::Imu>(
		"/imu/data_raw", rclcpp::SensorDataQoS(),
		std::bind(&RawOdometry::onImu, this, std::placeholders::_1));
	this->_dvlSub = this->create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
		"/dvl/velocity", 10,
		std::bind(&RawOdometry::onDvl, this, std::placeholders::_1));
}

void	RawOdometry::onDvl(geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr msg)
{
	this->_vx = msg->twist.twist.linear.x;
	this->_vy = msg->twist.twist.linear.y;
	this->_dvlT = rclcpp::Time(msg->header.stamp).seconds();
	this->_haveDvl = true;
}

void	RawOdometry::onImu(sensor_msgs::msg::Imu::SharedPtr msg)
{
	nav_msgs::msg::Odometry	out;
	double	t;
	double	dt;
	double	wz;
	double	vx;
	double	vy;
	bool	ok;

	t = rclcpp::Time(msg->header.stamp).seconds();
	if (!this->_haveImu)
	{
		this->_lastT = t;
		this->_haveImu = true;
		return ;
	}
	dt = t - this->_lastT;
	this->_lastT = t;
	if (dt <= 0.0 || dt > 0.5)
		return ;
	ok = this->_haveDvl && (t - this->_dvlT) <= this->_timeout;
	if (ok != this->_dvlOk && this->_haveDvl)
	{
		if (ok)
			RCLCPP_INFO(this->get_logger(), "DVL verisi geri geldi");
		else
			RCLCPP_WARN(this->get_logger(), "DVL verisi %.1f s'dir yok, hiz 0 varsayiliyor", this->_timeout);
		this->_dvlOk = ok;
	}
	vx = 0.0;
	vy = 0.0;
	if (ok)
	{
		vx = this->_vx;
		vy = this->_vy;
	}
	wz = msg->angular_velocity.z;
	this->_yaw += wz * dt;
	while (this->_yaw > M_PI)
		this->_yaw -= 2.0 * M_PI;
	while (this->_yaw < -M_PI)
		this->_yaw += 2.0 * M_PI;
	this->_x += (std::cos(this->_yaw) * vx - std::sin(this->_yaw) * vy) * dt;
	this->_y += (std::sin(this->_yaw) * vx + std::cos(this->_yaw) * vy) * dt;
	out.header.stamp = msg->header.stamp;
	out.header.frame_id = "odom";
	out.child_frame_id = "base_link";
	out.pose.pose.position.x = this->_x;
	out.pose.pose.position.y = this->_y;
	out.pose.pose.orientation.z = std::sin(this->_yaw / 2.0);
	out.pose.pose.orientation.w = std::cos(this->_yaw / 2.0);
	out.twist.twist.linear.x = vx;
	out.twist.twist.linear.y = vy;
	out.twist.twist.angular.z = wz;
	this->_pub->publish(out);
}
