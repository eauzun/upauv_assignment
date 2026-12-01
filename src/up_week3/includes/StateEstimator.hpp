#ifndef STATEESTIMATOR_HPP
# define STATEESTIMATOR_HPP

# include <memory>
# include <string>
# include <Eigen/Dense>
# include "rclcpp/rclcpp.hpp"
# include "sensor_msgs/msg/imu.hpp"
# include "sensor_msgs/msg/magnetic_field.hpp"
# include "nav_msgs/msg/odometry.hpp"
# include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"
# include "tf2_ros/transform_broadcaster.h"

struct	s_cfg
{
	double		rate;
	double		calibTime;
	double		timeout;
	double		gyroNoise;
	double		gyroBiasWalk;
	double		accelNoise;
	double		velWalk;
	double		dvlNoise;
	double		magNoise;
	double		p0Pos;
	double		p0Yaw;
	double		p0Vel;
	double		p0Bias;
	bool		useMag;
	bool		useAccel;
	std::string	odomFrame;
	std::string	baseFrame;
};

struct	s_sensor
{
	double	last;
	bool	have;
	bool	ok;
};

struct	s_calib
{
	bool	active;
	double	t0;
	double	gyro;
	double	accX;
	double	accY;
	double	dvlX;
	double	dvlY;
	double	magX;
	double	magY;
	int		nImu;
	int		nDvl;
	int		nMag;
};

class StateEstimator : public rclcpp::Node
{
	public:
		StateEstimator(void);
		StateEstimator(StateEstimator const &src);
		StateEstimator	&operator=(StateEstimator const &rhs);
		~StateEstimator(void);

	private:
		void	declareParams(void);
		void	readParams(void);
		void	reset(void);
		void	copyData(StateEstimator const &src);
		void	connect(void);
		double	param(std::string const &name);
		void	onImu(sensor_msgs::msg::Imu::SharedPtr msg);
		void	onMag(sensor_msgs::msg::MagneticField::SharedPtr msg);
		void	onDvl(geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr msg);
		void	onTimer(void);
		void	predict(double t);
		void	correct(Eigen::MatrixXd const &H, Eigen::VectorXd const &innov, double sigma);
		void	checkSensors(double t);
		void	finishCalibration(double t);
		void	publish(rclcpp::Time const &stamp);
		static double	wrap(double a);

		rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr	_imuSub;
		rclcpp::Subscription<sensor_msgs::msg::MagneticField>::SharedPtr	_magSub;
		rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr	_dvlSub;
		rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr	_pub;
		rclcpp::TimerBase::SharedPtr	_timer;
		std::unique_ptr<tf2_ros::TransformBroadcaster>	_tf;

		s_cfg			_cfg;
		s_sensor		_imu;
		s_sensor		_dvl;
		s_sensor		_mag;
		s_calib			_cal;
		Eigen::VectorXd	_x;
		Eigen::MatrixXd	_P;
		double			_t;
		double			_wEst;
		double			_wz;
		double			_ax;
		double			_ay;
		double			_accBiasX;
		double			_accBiasY;
		double			_dvlBiasX;
		double			_dvlBiasY;
		double			_magRef;
		bool			_ready;
};

#endif
