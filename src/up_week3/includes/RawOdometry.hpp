#ifndef RAWODOMETRY_HPP
# define RAWODOMETRY_HPP

# include "rclcpp/rclcpp.hpp"
# include "sensor_msgs/msg/imu.hpp"
# include "nav_msgs/msg/odometry.hpp"
# include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"

class RawOdometry : public rclcpp::Node
{
	public:
		RawOdometry(void);
		RawOdometry(RawOdometry const &src);
		RawOdometry	&operator=(RawOdometry const &rhs);
		~RawOdometry(void);

	private:
		void	declareParams(void);
		void	readParams(void);
		void	copyData(RawOdometry const &src);
		void	connect(void);
		void	onImu(sensor_msgs::msg::Imu::SharedPtr msg);
		void	onDvl(geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr msg);

		rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr	_imuSub;
		rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr	_dvlSub;
		rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr	_pub;
		double	_x;
		double	_y;
		double	_yaw;
		double	_vx;
		double	_vy;
		double	_dvlT;
		double	_lastT;
		double	_timeout;
		bool	_haveDvl;
		bool	_haveImu;
		bool	_dvlOk;
};

#endif
