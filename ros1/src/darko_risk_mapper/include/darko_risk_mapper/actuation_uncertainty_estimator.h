#pragma once

#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>

#include <cmath>
#include <algorithm>
#include <vector>

class ActuationUncertaintyEstimator
{
public:
  struct PoseCov2D {
    // covariance on position (x,y) and heading theta
    double Pxx{0.0};
    double Pxy{0.0};
    double Pyy{0.0};
    double Ptt{0.0};
  };

  ActuationUncertaintyEstimator()
  {
    // 16 Hz typical
    setWindowSeconds(3.0, 16.0);   // ~48 samples
    setMinSamples(20);
    setNeutralSigmas(0.0, 0.0);    // neutral until enough data
    setSoftStopParams(true, 0.03, 0.03);
    setDtLimits(1e-4, 0.5);
    setRelativeVelocityFloor(0.1);

    // Optional decay of accumulated covariance (per second)
    // 0.0 => no decay, covariance only increases
    setCovDecayRate(0.2);

    reset();
  }

  // ----- Inputs -----
  void setLastCmd(const geometry_msgs::Twist& cmd)
  {  
    last_cmd_ = cmd;
    has_cmd_ = true;
  }

  void updateFromOdom(const nav_msgs::Odometry& msg)
  {
    const ros::Time t = msg.header.stamp;

    if (!has_prev_)
    {
      prev_time_ = t;
      // last_theta_ = angleFromQuat(msg.pose.pose.orientation);
      has_prev_ = true;
      return;
    }
    if (!has_cmd_)
    {
      prev_time_ = t;
      // last_theta_ = angleFromQuat(msg.pose.pose.orientation);
      return;
    }

    const double theta = angleFromQuat(msg.pose.pose.orientation);

    double dt = (t - prev_time_).toSec();
    if (dt < min_dt_ || dt > max_dt_) return;
    prev_time_ = t;

    // Wheel odom velocity measurement (base frame velocities)
    const double v_odom = msg.twist.twist.linear.x;
    const double w_odom = msg.twist.twist.angular.z;

    const double v_cmd = last_cmd_.linear.x;
    const double w_cmd = last_cmd_.angular.z;

    // Residuals (what happened - what we asked)
    double r_v = v_odom - v_cmd;
    double r_w = w_odom - w_cmd;

    // if (std::fabs(v_cmd) < v_gate_ && std::fabs(w_cmd) < w_gate_)
    // {
    //   return;
    // }

    const bool turning = std::fabs(w_cmd) > 0.2;
    const bool moving  = std::fabs(v_cmd) > 0.1;

    if (!turning && !moving) return; // già lo fai, ma qui serve più forte

    // e soprattutto: se vuoi sigma_w affidabile, aggiorna buf_w_ SOLO quando turning
    if (turning) pushSample_(buf_w_, r_w, buf_max_);
    if (moving)  pushSample_(buf_v_, r_v, buf_max_);

    const double v_den = std::max(std::fabs(v_cmd), v_floor_);
    const double r_v_rel = r_v / v_den;
    const double r_w_per_m = r_w / v_den;
    pushSample_(buf_v_rel_, r_v_rel, buf_max_);
    pushSample_(buf_w_per_m_, r_w_per_m, buf_max_);

    // Robust bias + centered MAD sigma estimates
    if ((int)buf_v_.size() >= min_samples_)
    {
      bias_v_ = median_(buf_v_);
      sigma_v_ = robustSigmaMADCentered_(buf_v_, bias_v_);
    }
    else
    {
      bias_v_ = 0.0;
      sigma_v_ = neutral_sigma_v_;
    }

    if ((int)buf_w_.size() >= min_samples_)
    {
      bias_w_ = median_(buf_w_);
      sigma_w_ = robustSigmaMADCentered_(buf_w_, bias_w_);
    }
    else
    {
      bias_w_ = 0.0;
      sigma_w_ = neutral_sigma_w_;
    }

    sigma_w_ = std::max(sigma_w_, min_sigma_w_);
    sigma_v_ = std::max(sigma_v_, min_sigma_v_);

    if ((int)buf_v_rel_.size() >= min_samples_) k_v_rel_ = robustSigmaMAD_(buf_v_rel_);
    else k_v_rel_ = 0.0;

    if ((int)buf_w_per_m_.size() >= min_samples_) k_w_per_m_ = robustSigmaMAD_(buf_w_per_m_);
    else k_w_per_m_ = 0.0;

    // Propagate pose covariance using current sigmas
    propagatePoseCov_(theta, dt, sigma_v_, sigma_w_);

    // Optional: decay accumulated covariance a bit (helps avoid unbounded growth)
    if (cov_decay_rate_ > 0.0)
      applyCovDecay_(dt);
  }

  // ----- Configuration -----
  void setWindowSeconds(double sec, double expected_rate_hz)
  {
    sec = std::max(0.2, sec);
    expected_rate_hz = std::max(1.0, expected_rate_hz);
    buf_max_ = std::max(5, (int)std::round(sec * expected_rate_hz));
  }

  void setMinSamples(int n) { min_samples_ = std::max(5, n); }

  void setNeutralSigmas(double sigma_v, double sigma_w)
  {
    neutral_sigma_v_ = std::max(0.0, sigma_v);
    neutral_sigma_w_ = std::max(0.0, sigma_w);
  }

  void setSoftStopParams(bool enable, double v_soft, double w_soft)
  {
    use_soft_stop_ = enable;
    v_soft_ = std::max(1e-6, v_soft);
    w_soft_ = std::max(1e-6, w_soft);
  }

  void setDtLimits(double min_dt, double max_dt)
  {
    min_dt_ = std::max(1e-6, min_dt);
    max_dt_ = std::max(0.01, max_dt);
  }

  // Decay rate (1/s): e.g. 0.2 -> time constant ~5s
  void setCovDecayRate(double rate_per_sec)
  {
    cov_decay_rate_ = std::max(0.0, rate_per_sec);
  }

  void setRelativeVelocityFloor(double v_floor)
  {
    v_floor_ = std::max(1e-4, v_floor);
  }

  // ----- Outputs -----
  bool hasEstimate() const { return has_prev_ && has_cmd_; }

  // instantaneous (data-driven) velocity noise levels
  double getSigmaV() const { return sigma_v_; }
  double getSigmaW() const { return sigma_w_; }
  double getBiasV() const { return bias_v_; }
  double getBiasW() const { return bias_w_; }
  double getKVRel() const { return k_v_rel_; }
  double getKWPerM() const { return k_w_per_m_; }

  // pose uncertainty (accumulated)
  double getVarTheta() const { return std::max(0.0, cov_.Ptt); }
  double getSigmaTheta() const { return std::sqrt(getVarTheta()); }

  // If you want a single scalar variance for position:
  // - trace = Pxx+Pyy (isotropic equivalent)
  double getVarPosTrace() const { return std::max(0.0, cov_.Pxx + cov_.Pyy); }
  double getSigmaPosTrace() const { return std::sqrt(getVarPosTrace()); }

  // Or max axis variance (more conservative)
  double getVarPosMaxAxis() const { return std::max({0.0, cov_.Pxx, cov_.Pyy}); }
  double getSigmaPosMaxAxis() const { return std::sqrt(getVarPosMaxAxis()); }

  PoseCov2D getPoseCov() const { return cov_; }

  void reset()
  {
    has_prev_ = false;
    has_cmd_ = false;
    prev_time_ = ros::Time(0);
    last_theta_ = 0.0;

    buf_v_.clear();
    buf_w_.clear();
    buf_v_rel_.clear();
    buf_w_per_m_.clear();

    sigma_v_ = neutral_sigma_v_;
    sigma_w_ = neutral_sigma_w_;
    bias_v_ = 0.0;
    bias_w_ = 0.0;
    k_v_rel_ = 0.0;
    k_w_per_m_ = 0.0;

    cov_ = PoseCov2D{};
  }

private:
  // state
  bool has_prev_{false};
  bool has_cmd_{false};
  ros::Time prev_time_{0};
  double last_theta_{0.0};

  geometry_msgs::Twist last_cmd_;

  double v_gate_ = 0.05;   // m/s
  double w_gate_ = 0.10;   // rad/s

  // buffers
  std::vector<double> buf_v_;
  std::vector<double> buf_w_;
  std::vector<double> buf_v_rel_;
  std::vector<double> buf_w_per_m_;
  int buf_max_{48};
  int min_samples_{20};

  // neutral sigmas
  double neutral_sigma_v_{0.0};
  double neutral_sigma_w_{0.0};

  // instantaneous noise levels
  double sigma_v_{0.0};
  double sigma_w_{0.0};
  double bias_v_{0.0};
  double bias_w_{0.0};
  double k_v_rel_{0.0};
  double k_w_per_m_{0.0};

  // pose covariance (accumulated)
  PoseCov2D cov_;

  // dt limits
  double min_dt_{1e-4};
  double max_dt_{0.5};

  // soft-stop
  bool use_soft_stop_{true};
  double v_soft_{0.03};
  double w_soft_{0.03};
  double min_sigma_w_{0.005};   // rad/s
  double min_sigma_v_{0.002};   // m/s

  // covariance decay
  double cov_decay_rate_{0.0};
  double v_floor_{0.1};

  // ----- math helpers -----
  static double angleFromQuat(const geometry_msgs::Quaternion& q)
  {
    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny_cosp, cosy_cosp);
  }

  static void pushSample_(std::vector<double>& buf, double x, int max_n)
  {
    if ((int)buf.size() >= max_n) buf.erase(buf.begin());
    buf.push_back(x);
  }

  static double softWeight_(double abs_u, double u_soft)
  {
    // in [0,1], smooth, avoids hard deadzone:
    return abs_u / (abs_u + u_soft);
  }

  static double median_(std::vector<double> v)
  {
    const size_t n = v.size();
    if (n == 0) return 0.0;
    const size_t mid = n / 2;
    std::nth_element(v.begin(), v.begin() + mid, v.end());
    double m = v[mid];
    if (n % 2 == 0)
    {
      auto it = std::max_element(v.begin(), v.begin() + mid);
      m = 0.5 * (m + *it);
    }
    return m;
  }

  // Robust sigma via MAD: sigma ~= 1.4826 * median(|x - median(x)|)
  static double robustSigmaMAD_(const std::vector<double>& buf)
  {
    if (buf.size() < 5) return 0.0;
    std::vector<double> tmp = buf;
    const double med = median_(tmp);

    std::vector<double> dev;
    dev.reserve(buf.size());
    for (double x : buf) dev.push_back(std::fabs(x - med));
    const double mad = median_(dev);

    const double sigma = 1.4826 * mad;
    return std::max(0.0, sigma);
  }

  // Robust sigma via centered MAD around a provided center:
  // sigma ~= 1.4826 * median(|x - center|)
  static double robustSigmaMADCentered_(const std::vector<double>& buf, double center)
  {
    if (buf.size() < 5) return 0.0;

    std::vector<double> dev;
    dev.reserve(buf.size());
    for (double x : buf) dev.push_back(std::fabs(x - center));
    const double mad = median_(dev);

    const double sigma = 1.4826 * mad;
    return std::max(0.0, sigma);
  }

  void propagatePoseCov_(double theta, double dt, double sigma_v, double sigma_w)
  {
    // Noise on incremental motion:
    // ds = v dt, dtheta = w dt
    const double var_s  = (sigma_v * dt) * (sigma_v * dt);
    const double var_th = (sigma_w * dt) * (sigma_w * dt);

    // Project translational variance into world XY along current heading
    const double c = std::cos(theta);
    const double s = std::sin(theta);

    cov_.Pxx += var_s * c * c;
    cov_.Pyy += var_s * s * s;
    cov_.Pxy += var_s * s * c;

    cov_.Ptt += var_th;
  }

  void applyCovDecay_(double dt)
  {
    // exponential decay: P <- exp(-lambda dt) P
    const double a = std::exp(-cov_decay_rate_ * dt);
    cov_.Pxx *= a;
    cov_.Pxy *= a;
    cov_.Pyy *= a;
    cov_.Ptt *= a;
  }
};
