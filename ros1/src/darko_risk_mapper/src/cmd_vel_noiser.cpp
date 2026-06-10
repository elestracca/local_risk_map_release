#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <random>
#include <cmath>
#include <algorithm>

class CmdVelNoiser
{
public:
  CmdVelNoiser(ros::NodeHandle& nh)
  : nh_(nh)
  , gen_(rd_())
  {
    // Rumore istantaneo (white noise)
    nh_.param("linear_sigma",  linear_sigma_,  0.01);   // m/s
    nh_.param("angular_sigma", angular_sigma_, 0.008);  // rad/s

    // OU bias: sigma a regime (std stazionaria) e tau (tempo di correlazione)
    nh_.param("linear_bias_std",  linear_bias_std_,  0.00); // m/s (es: 0.02)
    nh_.param("angular_bias_std", angular_bias_std_, 0.00); // rad/s (es: 0.02)

    nh_.param("linear_bias_tau",  linear_bias_tau_,  2.0);  // s (es: 1-5)
    nh_.param("angular_bias_tau", angular_bias_tau_, 2.0);  // s

    nh_.param("max_linear_noise",  max_linear_noise_,  0.2);
    nh_.param("max_angular_noise", max_angular_noise_, 0.5);

    // Applica bias solo quando ci si muove? (come nel tuo codice)
    nh_.param("apply_bias_only_when_moving", apply_bias_only_when_moving_, true);
    nh_.param("moving_linear_threshold", moving_linear_threshold_, 0.1);

    // Se fermo, azzerare bias?
    nh_.param("reset_bias_when_stopped", reset_bias_when_stopped_, true);

    // Seed RNG: se >= 0 il rumore e' deterministico e riproducibile.
    // Se < 0 (default) si pesca un seed non deterministico, ma lo si logga
    // cosi' resta tracciato quale realizzazione ha prodotto un dato run.
    nh_.param("seed", seed_, -1);
    unsigned int actual_seed =
        (seed_ >= 0) ? static_cast<unsigned int>(seed_) : rd_();
    gen_.seed(actual_seed);
    ROS_INFO("cmd_vel_noiser RNG seed = %u (%s)", actual_seed,
             (seed_ >= 0) ? "fixed" : "random");

    sub_cmd_nom_ = nh_.subscribe("/nominal_cmd_vel", 10,
                                 &CmdVelNoiser::cmdCallback, this);

    pub_cmd_ = nh_.advertise<geometry_msgs::Twist>("/darko/move_base/cmd_vel", 10);

    dist_lin_ = std::normal_distribution<double>(0.0, linear_sigma_);
    dist_ang_ = std::normal_distribution<double>(0.0, angular_sigma_);

    dist_norm_ = std::normal_distribution<double>(0.0, 1.0);

    linear_bias_  = 0.0;
    angular_bias_ = 0.0;

    last_time_ = ros::Time(0);

    // ROS_INFO("cmd_vel noiser (OU bias) started");
  }

private:
  ros::NodeHandle nh_;
  ros::Subscriber sub_cmd_nom_;
  ros::Publisher  pub_cmd_;

  std::random_device rd_;
  std::mt19937 gen_;
  int seed_;

  std::normal_distribution<double> dist_lin_;
  std::normal_distribution<double> dist_ang_;
  std::normal_distribution<double> dist_norm_; // N(0,1)

  double linear_sigma_;
  double angular_sigma_;

  // OU parameters
  double linear_bias_std_;
  double angular_bias_std_;
  double linear_bias_tau_;
  double angular_bias_tau_;

  double max_linear_noise_;
  double max_angular_noise_;

  bool apply_bias_only_when_moving_;
  double moving_linear_threshold_;
  bool reset_bias_when_stopped_;

  double linear_bias_;
  double angular_bias_;

  ros::Time last_time_;

  static double clamp(double v, double min_v, double max_v)
  {
    return std::max(min_v, std::min(max_v, v));
  }

  // Discretizzazione esatta OU: bias con std stazionaria = bias_std, tau = bias_tau
  double ouStep(double current_bias, double dt, double bias_std, double bias_tau)
  {
    if (bias_std <= 0.0) return 0.0;               // se vuoi bias disattivo
    if (bias_tau <= 1e-6) return bias_std * dist_norm_(gen_); // tau ~ 0 => quasi white

    const double alpha = std::exp(-dt / bias_tau);
    const double noise_scale = bias_std * std::sqrt(std::max(0.0, 1.0 - alpha * alpha));
    return alpha * current_bias + noise_scale * dist_norm_(gen_);
  }

  void cmdCallback(const geometry_msgs::Twist::ConstPtr& msg)
  {
    geometry_msgs::Twist noisy = *msg;

    // TEMPORARY FIX: Compensate for Gazebo plugin gain 0.692 on angular velocity
    // The plugin attenuates the input by 0.692, so we boost it by 1/0.692 to target the desired velocity.
    const double gazebo_agular_gain = 0.692;
    if (std::abs(noisy.angular.z) > 1e-6) {
        noisy.angular.z /= gazebo_agular_gain;
    }

    
    ros::Time now = ros::Time::now();
    double dt = 0.02; // fallback
    if (std::abs(msg->linear.x)  < 0.001 &&
        std::abs(msg->angular.z) < 0.001)
    {
      // reset bias e timer
      linear_bias_  = 0.0;
      angular_bias_ = 0.0;
      last_time_    = ros::Time(0);

      pub_cmd_.publish(*msg);
      return;
    }
    if (!last_time_.isZero())
    {
      dt = (now - last_time_).toSec();
      // evita dt assurdi (salti di clock / startup)
      dt = clamp(dt, 0.001, 0.2);
    }
    last_time_ = now;

    const bool moving = (std::abs(msg->linear.x) > moving_linear_threshold_);

    // Aggiorna bias OU
    if (!apply_bias_only_when_moving_ || moving)
    {
      linear_bias_  = ouStep(linear_bias_,  dt, linear_bias_std_,  linear_bias_tau_);
      angular_bias_ = ouStep(angular_bias_, dt, angular_bias_std_, angular_bias_tau_);
    }
    else if (reset_bias_when_stopped_)
    {
      linear_bias_  = 0.0;
      angular_bias_ = 0.0;
    }

    // Rumore istantaneo (white)
    double n_lin = dist_lin_(gen_);
    double n_ang = dist_ang_(gen_);

    n_lin = clamp(n_lin, -max_linear_noise_, max_linear_noise_);
    n_ang = clamp(n_ang, -max_angular_noise_, max_angular_noise_);

    // Applica
    noisy.linear.x  += n_lin + linear_bias_;
    noisy.angular.z += n_ang + angular_bias_;

    pub_cmd_.publish(noisy);
  }
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "cmd_vel_noiser");
  ros::NodeHandle nh("~");

  CmdVelNoiser noiser(nh);
  ros::spin();
  return 0;
}
