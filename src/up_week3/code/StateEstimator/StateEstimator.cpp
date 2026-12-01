#include "StateEstimator.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include "geometry_msgs/msg/transform_stamped.hpp"

static double const	kLostRateStd = 0.2;

static void	clearSensor(s_sensor &s)
{
	s.last = 0.0;
	s.have = false;
	s.ok = true;
}

static void	clearCalib(s_calib &c)
{
	c.active = false;
	c.t0 = 0.0;
	c.gyro = 0.0;
	c.accX = 0.0;
	c.accY = 0.0;
	c.dvlX = 0.0;
	c.dvlY = 0.0;
	c.magX = 0.0;
	c.magY = 0.0;
	c.nImu = 0;
	c.nDvl = 0;
	c.nMag = 0;
}

StateEstimator::StateEstimator(void) : rclcpp::Node("state_estimator")
{
	this->declareParams();
	this->readParams();
	this->reset();
	this->connect();
}

StateEstimator::StateEstimator(StateEstimator const &src)
	: rclcpp::Node(std::string(src.get_name()) + "_copy")
{
	this->copyData(src);
	this->connect();
}

StateEstimator	&StateEstimator::operator=(StateEstimator const &rhs)
{
	if (this != &rhs)
	{
		this->copyData(rhs);
		this->connect();
	}
	return (*this);
}

StateEstimator::~StateEstimator(void)
{
}

double	StateEstimator::param(std::string const &name)
{
	return (this->get_parameter(name).as_double());
}

void	StateEstimator::declareParams(void)
{
	this->declare_parameter("rate", 50.0);
	this->declare_parameter("calib_time", 5.0);
	this->declare_parameter("sensor_timeout", 2.0);
	this->declare_parameter("gyro_noise", 0.005);
	this->declare_parameter("gyro_bias_walk", 1.0e-5);
	this->declare_parameter("accel_noise", 0.05);
	this->declare_parameter("vel_walk", 0.05);
	this->declare_parameter("dvl_noise", 0.01);
	this->declare_parameter("mag_noise", 0.02);
	this->declare_parameter("p0_pos", 1.0e-4);
	this->declare_parameter("p0_yaw", 5.0e-3);
	this->declare_parameter("p0_vel", 2.0e-2);
	this->declare_parameter("p0_gyro_bias", 5.0e-4);
	this->declare_parameter("use_mag", true);
	this->declare_parameter("use_accel", true);
	this->declare_parameter("odom_frame", std::string("odom"));
	this->declare_parameter("base_frame", std::string("base_link"));
}

void	StateEstimator::readParams(void)
{
	this->_cfg.rate = this->param("rate");
	this->_cfg.calibTime = this->param("calib_time");
	this->_cfg.timeout = this->param("sensor_timeout");
	this->_cfg.gyroNoise = this->param("gyro_noise");
	this->_cfg.gyroBiasWalk = this->param("gyro_bias_walk");
	this->_cfg.accelNoise = this->param("accel_noise");
	this->_cfg.velWalk = this->param("vel_walk");
	this->_cfg.dvlNoise = this->param("dvl_noise");
	this->_cfg.magNoise = this->param("mag_noise");
	this->_cfg.p0Pos = this->param("p0_pos");
	this->_cfg.p0Yaw = this->param("p0_yaw");
	this->_cfg.p0Vel = this->param("p0_vel");
	this->_cfg.p0Bias = this->param("p0_gyro_bias");
	this->_cfg.useMag = this->get_parameter("use_mag").as_bool();
	this->_cfg.useAccel = this->get_parameter("use_accel").as_bool();
	this->_cfg.odomFrame = this->get_parameter("odom_frame").as_string();
	this->_cfg.baseFrame = this->get_parameter("base_frame").as_string();
	if (this->_cfg.rate <= 0.0)
	{
		RCLCPP_WARN(this->get_logger(), "rate gecersiz, 50 Hz kullaniliyor");
		this->_cfg.rate = 50.0;
	}
	if (this->_cfg.calibTime < 0.0)
		this->_cfg.calibTime = 0.0;
}

void	StateEstimator::reset(void)
{
	this->_x = Eigen::VectorXd::Zero(6);
	this->_P = Eigen::MatrixXd::Zero(6, 6);
	this->_t = 0.0;
	this->_wEst = 0.0;
	this->_wz = 0.0;
	this->_ax = 0.0;
	this->_ay = 0.0;
	this->_accBiasX = 0.0;
	this->_accBiasY = 0.0;
	this->_dvlBiasX = 0.0;
	this->_dvlBiasY = 0.0;
	this->_magRef = 0.0;
	this->_ready = false;
	clearSensor(this->_imu);
	clearSensor(this->_dvl);
	clearSensor(this->_mag);
	clearCalib(this->_cal);
}

void	StateEstimator::copyData(StateEstimator const &src)
{
	this->_cfg = src._cfg;
	this->_imu = src._imu;
	this->_dvl = src._dvl;
	this->_mag = src._mag;
	this->_cal = src._cal;
	this->_x = src._x;
	this->_P = src._P;
	this->_t = src._t;
	this->_wEst = src._wEst;
	this->_wz = src._wz;
	this->_ax = src._ax;
	this->_ay = src._ay;
	this->_accBiasX = src._accBiasX;
	this->_accBiasY = src._accBiasY;
	this->_dvlBiasX = src._dvlBiasX;
	this->_dvlBiasY = src._dvlBiasY;
	this->_magRef = src._magRef;
	this->_ready = src._ready;
}

void	StateEstimator::connect(void)
{
	this->_pub = this->create_publisher<nav_msgs::msg::Odometry>("/odometry/filtered", 10);
	this->_tf = std::make_unique<tf2_ros::TransformBroadcaster>(this);
	this->_imuSub = this->create_subscription<sensor_msgs::msg::Imu>(
		"/imu/data_raw", rclcpp::SensorDataQoS(),
		std::bind(&StateEstimator::onImu, this, std::placeholders::_1));
	this->_magSub = this->create_subscription<sensor_msgs::msg::MagneticField>(
		"/imu/mag", rclcpp::SensorDataQoS(),
		std::bind(&StateEstimator::onMag, this, std::placeholders::_1));
	this->_dvlSub = this->create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
		"/dvl/velocity", 10,
		std::bind(&StateEstimator::onDvl, this, std::placeholders::_1));
	this->_timer = this->create_wall_timer(
		std::chrono::duration<double>(1.0 / this->_cfg.rate),
		std::bind(&StateEstimator::onTimer, this));
	RCLCPP_INFO(this->get_logger(),
		"state_estimator: %.0f Hz, use_mag=%d, use_accel=%d, kalibrasyon %.1f s",
		this->_cfg.rate, this->_cfg.useMag, this->_cfg.useAccel, this->_cfg.calibTime);
}

double	StateEstimator::wrap(double a)
{
	while (a > M_PI)
		a -= 2.0 * M_PI;
	while (a < -M_PI)
		a += 2.0 * M_PI;
	return (a);
}

void	StateEstimator::onImu(sensor_msgs::msg::Imu::SharedPtr msg)
{
	double	t;

	t = this->now().seconds();
	this->_wz = msg->angular_velocity.z;
	this->_ax = msg->linear_acceleration.x;
	this->_ay = msg->linear_acceleration.y;
	this->_imu.last = t;
	this->_imu.have = true;
	if (!this->_imu.ok)
	{
		this->_imu.ok = true;
		RCLCPP_INFO(this->get_logger(), "IMU verisi geri geldi, kullanilmaya devam ediliyor");
	}
	if (this->_cal.active)
	{
		this->_cal.gyro += this->_wz;
		this->_cal.accX += this->_ax;
		this->_cal.accY += this->_ay;
		this->_cal.nImu++;
	}
}

void	StateEstimator::onMag(sensor_msgs::msg::MagneticField::SharedPtr msg)
{
	Eigen::MatrixXd	H;
	Eigen::VectorXd	innov(1);
	double			t;
	double			bx;
	double			by;

	t = this->now().seconds();
	bx = msg->magnetic_field.x;
	by = msg->magnetic_field.y;
	this->_mag.last = t;
	this->_mag.have = true;
	if (!this->_mag.ok)
	{
		this->_mag.ok = true;
		RCLCPP_INFO(this->get_logger(), "manyetometre verisi geri geldi, kullanilmaya devam ediliyor");
	}
	if (!this->_cfg.useMag)
		return ;
	if (this->_cal.active)
	{
		this->_cal.magX += bx;
		this->_cal.magY += by;
		this->_cal.nMag++;
		return ;
	}
	if (!this->_ready)
		return ;
	this->predict(t);
	H = Eigen::MatrixXd::Zero(1, 6);
	H(0, 2) = 1.0;
	innov(0) = wrap(wrap(this->_magRef - std::atan2(by, bx)) - this->_x(2));
	this->correct(H, innov, this->_cfg.magNoise);
}

void	StateEstimator::onDvl(geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr msg)
{
	Eigen::MatrixXd	H;
	Eigen::VectorXd	innov(2);
	double			t;
	double			vx;
	double			vy;

	t = this->now().seconds();
	vx = msg->twist.twist.linear.x;
	vy = msg->twist.twist.linear.y;
	this->_dvl.last = t;
	this->_dvl.have = true;
	if (!this->_dvl.ok)
	{
		this->_dvl.ok = true;
		RCLCPP_INFO(this->get_logger(), "DVL verisi geri geldi, kullanilmaya devam ediliyor");
	}
	if (this->_cal.active)
	{
		this->_cal.dvlX += vx;
		this->_cal.dvlY += vy;
		this->_cal.nDvl++;
		return ;
	}
	if (!this->_ready)
		return ;
	this->predict(t);
	H = Eigen::MatrixXd::Zero(2, 6);
	H(0, 3) = 1.0;
	H(1, 4) = 1.0;
	innov(0) = (vx - this->_dvlBiasX) - this->_x(3);
	innov(1) = (vy - this->_dvlBiasY) - this->_x(4);
	this->correct(H, innov, this->_cfg.dvlNoise);
}

void	StateEstimator::predict(double t)
{
	Eigen::MatrixXd	F;
	Eigen::MatrixXd	Q;
	double	dt;
	double	w;
	double	ax;
	double	ay;
	double	c;
	double	s;
	double	vx;
	double	vy;
	double	psi;

	dt = t - this->_t;
	if (dt <= 0.0)
		return ;
	if (dt > 1.0)
	{
		this->_t = t;
		return ;
	}
	psi = this->_x(2);
	vx = this->_x(3);
	vy = this->_x(4);
	c = std::cos(psi);
	s = std::sin(psi);
	w = 0.0;
	ax = 0.0;
	ay = 0.0;
	if (this->_imu.ok)
	{
		w = this->_wz - this->_x(5);
		if (this->_cfg.useAccel)
		{
			ax = this->_ax - this->_accBiasX;
			ay = this->_ay - this->_accBiasY;
		}
	}
	F = Eigen::MatrixXd::Identity(6, 6);
	F(0, 2) = (-s * vx - c * vy) * dt;
	F(0, 3) = c * dt;
	F(0, 4) = -s * dt;
	F(1, 2) = (c * vx - s * vy) * dt;
	F(1, 3) = s * dt;
	F(1, 4) = c * dt;
	F(3, 4) = w * dt;
	F(4, 3) = -w * dt;
	if (this->_imu.ok)
	{
		F(2, 5) = -dt;
		F(3, 5) = -vy * dt;
		F(4, 5) = vx * dt;
	}
	Q = Eigen::MatrixXd::Zero(6, 6);
	if (this->_imu.ok)
		Q(2, 2) = std::pow(this->_cfg.gyroNoise * dt, 2);
	else
		Q(2, 2) = std::pow(kLostRateStd * dt, 2);
	Q(3, 3) = std::pow(this->_cfg.accelNoise * dt, 2)
		+ this->_cfg.velWalk * this->_cfg.velWalk * dt;
	Q(4, 4) = Q(3, 3);
	Q(5, 5) = this->_cfg.gyroBiasWalk * this->_cfg.gyroBiasWalk * dt;
	this->_x(0) = this->_x(0) + (c * vx - s * vy) * dt;
	this->_x(1) = this->_x(1) + (s * vx + c * vy) * dt;
	this->_x(2) = wrap(psi + w * dt);
	this->_x(3) = vx + (ax + w * vy) * dt;
	this->_x(4) = vy + (ay - w * vx) * dt;
	this->_P = F * this->_P * F.transpose() + Q;
	this->_wEst = w;
	this->_t = t;
}

void	StateEstimator::correct(Eigen::MatrixXd const &H, Eigen::VectorXd const &innov, double sigma)
{
	Eigen::MatrixXd	R;
	Eigen::MatrixXd	S;
	Eigen::MatrixXd	K;
	Eigen::MatrixXd	IKH;

	R = Eigen::MatrixXd::Identity(H.rows(), H.rows()) * sigma * sigma;
	S = H * this->_P * H.transpose() + R;
	K = this->_P * H.transpose() * S.inverse();
	this->_x += K * innov;
	IKH = Eigen::MatrixXd::Identity(6, 6) - K * H;
	this->_P = IKH * this->_P * IKH.transpose() + K * R * K.transpose();
	this->_x(2) = wrap(this->_x(2));
}

void	StateEstimator::checkSensors(double t)
{
	if (this->_imu.have && this->_imu.ok && t - this->_imu.last > this->_cfg.timeout)
	{
		this->_imu.ok = false;
		RCLCPP_WARN(this->get_logger(),
			"IMU verisi %.1f s'dir yok, kestirim DVL ve manyetometreyle suruyor", this->_cfg.timeout);
	}
	if (this->_dvl.have && this->_dvl.ok && t - this->_dvl.last > this->_cfg.timeout)
	{
		this->_dvl.ok = false;
		RCLCPP_WARN(this->get_logger(),
			"DVL verisi %.1f s'dir yok, hiz duzeltmesi durdu, kestirim IMU ve manyetometreyle suruyor",
			this->_cfg.timeout);
	}
	if (this->_cfg.useMag && this->_mag.have && this->_mag.ok
		&& t - this->_mag.last > this->_cfg.timeout)
	{
		this->_mag.ok = false;
		RCLCPP_WARN(this->get_logger(),
			"manyetometre verisi %.1f s'dir yok, yaw duzeltmesi durdu, kestirim gyro ile suruyor",
			this->_cfg.timeout);
	}
}

void	StateEstimator::finishCalibration(double t)
{
	double	bg;

	if (this->_cal.nImu == 0 || this->_cal.nDvl == 0
		|| (this->_cfg.useMag && this->_cal.nMag == 0))
		return ;
	bg = this->_cal.gyro / this->_cal.nImu;
	if (this->_cfg.useAccel)
	{
		this->_accBiasX = this->_cal.accX / this->_cal.nImu;
		this->_accBiasY = this->_cal.accY / this->_cal.nImu;
	}
	this->_dvlBiasX = this->_cal.dvlX / this->_cal.nDvl;
	this->_dvlBiasY = this->_cal.dvlY / this->_cal.nDvl;
	if (this->_cfg.useMag)
		this->_magRef = std::atan2(this->_cal.magY / this->_cal.nMag,
			this->_cal.magX / this->_cal.nMag);
	this->_x = Eigen::VectorXd::Zero(6);
	this->_x(5) = bg;
	this->_P = Eigen::MatrixXd::Zero(6, 6);
	this->_P(0, 0) = this->_cfg.p0Pos * this->_cfg.p0Pos;
	this->_P(1, 1) = this->_cfg.p0Pos * this->_cfg.p0Pos;
	this->_P(2, 2) = this->_cfg.p0Yaw * this->_cfg.p0Yaw;
	this->_P(3, 3) = this->_cfg.p0Vel * this->_cfg.p0Vel;
	this->_P(4, 4) = this->_cfg.p0Vel * this->_cfg.p0Vel;
	this->_P(5, 5) = this->_cfg.p0Bias * this->_cfg.p0Bias;
	this->_t = t;
	this->_cal.active = false;
	this->_ready = true;
	RCLCPP_INFO(this->get_logger(),
		"kalibrasyon tamam: gyro bias %.5f rad/s, DVL bias (%.4f, %.4f) m/s, ivme bias (%.4f, %.4f) m/s2",
		bg, this->_dvlBiasX, this->_dvlBiasY, this->_accBiasX, this->_accBiasY);
}

void	StateEstimator::onTimer(void)
{
	rclcpp::Time	stamp;
	double			t;

	stamp = this->now();
	t = stamp.seconds();
	this->checkSensors(t);
	if (this->_ready)
	{
		this->predict(t);
		this->publish(stamp);
		return ;
	}
	if (!this->_cal.active)
	{
		if (this->_imu.have && this->_dvl.have && (this->_mag.have || !this->_cfg.useMag))
		{
			this->_cal.active = true;
			this->_cal.t0 = t;
			RCLCPP_INFO(this->get_logger(),
				"kalibrasyon basladi: arac %.1f s boyunca duragan olmali", this->_cfg.calibTime);
		}
		return ;
	}
	if (t - this->_cal.t0 >= this->_cfg.calibTime)
		this->finishCalibration(t);
}

void	StateEstimator::publish(rclcpp::Time const &stamp)
{
	nav_msgs::msg::Odometry					out;
	geometry_msgs::msg::TransformStamped	tf;
	double									qz;
	double									qw;

	qz = std::sin(this->_x(2) / 2.0);
	qw = std::cos(this->_x(2) / 2.0);
	out.header.stamp = stamp;
	out.header.frame_id = this->_cfg.odomFrame;
	out.child_frame_id = this->_cfg.baseFrame;
	out.pose.pose.position.x = this->_x(0);
	out.pose.pose.position.y = this->_x(1);
	out.pose.pose.orientation.z = qz;
	out.pose.pose.orientation.w = qw;
	out.twist.twist.linear.x = this->_x(3);
	out.twist.twist.linear.y = this->_x(4);
	out.twist.twist.angular.z = this->_wEst;
	out.pose.covariance[0] = this->_P(0, 0);
	out.pose.covariance[1] = this->_P(0, 1);
	out.pose.covariance[5] = this->_P(0, 2);
	out.pose.covariance[6] = this->_P(1, 0);
	out.pose.covariance[7] = this->_P(1, 1);
	out.pose.covariance[11] = this->_P(1, 2);
	out.pose.covariance[30] = this->_P(2, 0);
	out.pose.covariance[31] = this->_P(2, 1);
	out.pose.covariance[35] = this->_P(2, 2);
	out.pose.covariance[14] = 1e-6;
	out.pose.covariance[21] = 1e-6;
	out.pose.covariance[28] = 1e-6;
	out.twist.covariance[0] = this->_P(3, 3);
	out.twist.covariance[1] = this->_P(3, 4);
	out.twist.covariance[6] = this->_P(4, 3);
	out.twist.covariance[7] = this->_P(4, 4);
	out.twist.covariance[35] = this->_cfg.gyroNoise * this->_cfg.gyroNoise + this->_P(5, 5);
	out.twist.covariance[14] = 1e-6;
	out.twist.covariance[21] = 1e-6;
	out.twist.covariance[28] = 1e-6;
	this->_pub->publish(out);
	tf.header = out.header;
	tf.child_frame_id = this->_cfg.baseFrame;
	tf.transform.translation.x = this->_x(0);
	tf.transform.translation.y = this->_x(1);
	tf.transform.rotation.z = qz;
	tf.transform.rotation.w = qw;
	this->_tf->sendTransform(tf);
}
