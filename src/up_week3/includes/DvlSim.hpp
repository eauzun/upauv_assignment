#ifndef DVLSIM_HPP
# define DVLSIM_HPP

# include <random>
# include <string>
# include "rclcpp/rclcpp.hpp"
# include "geometry_msgs/msg/twist.hpp"
# include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"

class DvlSim : public rclcpp::Node
{
	public:
		DvlSim(void);
		DvlSim(DvlSim const &src);
		DvlSim	&operator=(DvlSim const &rhs);
		~DvlSim(void);

	private:
		void	declareParams(void);
		void	readParams(void);
		void	copyData(DvlSim const &src);
		void	connect(void);
		void	onCommand(const geometry_msgs::msg::Twist &msg);
		void	publishVelocity(void);

		rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr	_sub;
		rclcpp::TimerBase::SharedPtr	_timer;
		rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr	_pub;
		std::mt19937						_gen;
		std::normal_distribution<double>	_noise;
		std::string	_topic;
		double		_period;
		double		_sigma;
		double		_biasX;
		double		_biasY;
		double		_commandX;
		double		_commandY;
		bool		_wasEnabled;
};

#endif
