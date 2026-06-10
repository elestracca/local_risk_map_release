#pragma once

#include <obstacle_detector/Obstacles.h>
#include "obstacle_detector/utilities/kalman.h"
#include <ros/ros.h>
#include <deque>
#include <algorithm>
#include <cmath>

namespace obstacle_detector
{

class TrackedObstacle {
public:
  TrackedObstacle(const CircleObstacle& obstacle)
    : obstacle_(obstacle), kf_x_(0, 1, 2), kf_y_(0, 1, 2), kf_r_(0, 1, 1)
  {
    id_ = s_next_id_++;
    fade_counter_ = s_fade_counter_size_;
    dynamic_counter_ = 0;
    is_static_confirmed_ = true;
    age_ = 0;
    initKF();
  }

  // --- Prediction only (NO correction here) ---
  void predictState() {
    kf_x_.predictState();
    kf_y_.predictState();
    kf_r_.predictState();

    // When fading (no correction received), inflate position variance
    // so the risk map treats this obstacle with growing uncertainty.
    // Normal Q adds ~1.7e-6 per frame which is negligible.
    // We add substantial extra variance: grows quadratically with fade depth.
    if (fade_counter_ < s_fade_counter_size_) {
      const int frames_without_correction = s_fade_counter_size_ - fade_counter_;
      // ~0.002 m² per frame, growing with fade depth → after 10 frames: ~0.11 m² total
      const double fade_boost = s_fade_variance_rate_ * frames_without_correction;
      kf_x_.P(0,0) += fade_boost;
      kf_y_.P(0,0) += fade_boost;
      // Also inflate radius variance slightly
      kf_r_.P(0,0) += fade_boost * 0.25;
    }

    obstacle_.center.x   = kf_x_.q_pred(0);
    obstacle_.center.y   = kf_y_.q_pred(0);
    obstacle_.velocity.x = kf_x_.q_pred(1);
    obstacle_.velocity.y = kf_y_.q_pred(1);
    obstacle_.radius     = kf_r_.q_pred(0);

    obstacle_.var_x  = kf_x_.P(0,0);
    obstacle_.var_y  = kf_y_.P(0,0);
    obstacle_.var_r  = kf_r_.P(0,0) + kf_r_.R(0,0);  // S = P_pred + R (innovation variance)
    obstacle_.var_vx = kf_x_.P(1,1);
    obstacle_.var_vy = kf_y_.P(1,1);

    fade_counter_--;
    age_++;
  }

  // --- Correction only when a new measurement arrives ---
  void correctState(const CircleObstacle& z) {
    const double R_min = 1e-6;
    const double R_max = 1e-1;
    const double alpha = 0.7;   // EWMA smoothing for x,y

    // --- R estimation for x, y (innovation-based) ---
    double ex = z.center.x - kf_x_.q_pred(0);
    double ey = z.center.y - kf_y_.q_pred(0);

    double Px = kf_x_.P(0,0);
    double Py = kf_y_.P(0,0);

    double Rx_hat = std::max(R_min, ex*ex - Px);
    double Ry_hat = std::max(R_min, ey*ey - Py);

    double Rx_in = std::max(R_min, z.var_x);
    double Ry_in = std::max(R_min, z.var_y);

    double Rx_target = std::max(Rx_in, Rx_hat);
    double Ry_target = std::max(Ry_in, Ry_hat);

    double val_x = alpha * kf_x_.R(0,0) + (1.0 - alpha) * Rx_target;
    kf_x_.R(0,0) = std::max(R_min, std::min(val_x, R_max));

    double val_y = alpha * kf_y_.R(0,0) + (1.0 - alpha) * Ry_target;
    kf_y_.R(0,0) = std::max(R_min, std::min(val_y, R_max));

    // --- R estimation for radius (same structure as x/y) ---
    double er = z.radius - kf_r_.q_pred(0);             // innovation (scarto)
    double Pr = kf_r_.P(0,0);
    double Rr_hat = std::max(R_min, er * er - Pr);      // innovation-based R estimate
    double Rr_fit = std::max(R_min, z.var_r);            // fitting error from lidar points
    double Rr_target = std::max(Rr_fit, Rr_hat);         // max of both sources

    const double alpha_r = 0.5;  // EWMA on R itself (lower = faster response to noise)
    double val_r = alpha_r * kf_r_.R(0,0) + (1.0 - alpha_r) * Rr_target;
    kf_r_.R(0,0) = std::max(R_min, std::min(val_r, R_max));

    // ROS_INFO_THROTTLE(2.0, "[Tracker ID=%d] er=%.6f Rr_hat=%.2e Rr_fit=%.2e Rr_tgt=%.2e R_r=%.2e z.r=%.4f pred_r=%.4f",
    //                   id_, er, Rr_hat, Rr_fit, Rr_target, kf_r_.R(0,0), z.radius, kf_r_.q_pred(0));

    // Update running average R for future obstacle initialization
    {
      const double ema = 0.3;
      if (!s_avg_R_initialized_) {
        s_avg_Rx_ = kf_x_.R(0,0);
        s_avg_Ry_ = kf_y_.R(0,0);
        s_avg_Rr_ = kf_r_.R(0,0);
        s_avg_R_initialized_ = true;
      } else {
        s_avg_Rx_ = (1.0 - ema) * s_avg_Rx_ + ema * kf_x_.R(0,0);
        s_avg_Ry_ = (1.0 - ema) * s_avg_Ry_ + ema * kf_y_.R(0,0);
        s_avg_Rr_ = (1.0 - ema) * s_avg_Rr_ + ema * kf_r_.R(0,0);
      }
    }

    // Set measurements
    kf_x_.y(0) = z.center.x;
    kf_y_.y(0) = z.center.y;
    kf_r_.y(0) = z.radius;

    // Correct
    kf_x_.correctState();
    kf_y_.correctState();
    kf_r_.correctState();

    // Output state (estimate)
    obstacle_.center.x   = kf_x_.q_est(0);
    obstacle_.center.y   = kf_y_.q_est(0);
    obstacle_.velocity.x = kf_x_.q_est(1);
    obstacle_.velocity.y = kf_y_.q_est(1);
    obstacle_.radius     = kf_r_.q_est(0);

    obstacle_.var_x  = kf_x_.P(0,0);
    obstacle_.var_y  = kf_y_.P(0,0);
    obstacle_.var_r  = kf_r_.P(0,0) + kf_r_.R(0,0);  // S = P_post + R (innovation variance)
    obstacle_.var_vx = kf_x_.P(1,1);
    obstacle_.var_vy = kf_y_.P(1,1);

    // Update history ONLY on corrected state
    position_history_.push_back(obstacle_.center);
    if (position_history_.size() > 10) position_history_.pop_front();

    fade_counter_ = s_fade_counter_size_;
  }

  void updateDynamicCounter(bool appears_dynamic) {
    bool was_static = is_static_confirmed_;

    if (appears_dynamic) {
      if (dynamic_counter_ < 10) dynamic_counter_++;
      // Faster static→dynamic: threshold 2 instead of 4 (~0.16s at 12.5Hz)
      if (is_static_confirmed_ && dynamic_counter_ >= 2) {
         is_static_confirmed_ = false;
      }
    } else {
      if (dynamic_counter_ > 0) dynamic_counter_--;
      // Strong hysteresis: counter must drop to 0 to revert to static.
      // This prevents direction changes (brief velocity dip) from causing
      // a dynamic obstacle to be reclassified as static.
      if (dynamic_counter_ < 1) {
        is_static_confirmed_ = true;
      }
    }

    if (was_static && !is_static_confirmed_) {
      recomputeQ(s_process_variance_dynamic_);
      // ROS_INFO("[TrackedObstacle] ID=%d STATICO -> DINAMICO (counter=%d, Q=%.4f, pos=(%.3f, %.3f))",
      //          id_, dynamic_counter_, s_process_variance_dynamic_, obstacle_.center.x, obstacle_.center.y);
    } else if (!was_static && is_static_confirmed_) {
      recomputeQ(s_process_variance_);
      // ROS_INFO("[TrackedObstacle] ID=%d DINAMICO -> STATICO (counter=%d, Q=%.4f, pos=(%.3f, %.3f))",
      //          id_, dynamic_counter_, s_process_variance_, obstacle_.center.x, obstacle_.center.y);
    }
  }

  bool isConfirmedDynamic() const {
    if (is_static_confirmed_) return false;
    return dynamic_counter_ >= 4;
  }

  bool hasConsistentMotion() const {
    if (position_history_.size() < 5) return false;

    double total_path = 0.0;
    for (size_t i = 0; i + 1 < position_history_.size(); ++i) {
      double dx = position_history_[i+1].x - position_history_[i].x;
      double dy = position_history_[i+1].y - position_history_[i].y;
      total_path += std::sqrt(dx*dx + dy*dy);
    }

    double dx_net = position_history_.back().x - position_history_.front().x;
    double dy_net = position_history_.back().y - position_history_.front().y;
    double net_disp = std::sqrt(dx_net*dx_net + dy_net*dy_net);

    // Spostamento netto >= 0.1m e percorso coerente (non zigzag)
    if (net_disp < 0.1) return false;
    return (total_path <= 1.5 * net_disp);
  }

  void getStableState(geometry_msgs::Point& mean_pos, double& var_x, double& var_y) const {
    mean_pos.x = 0.0; mean_pos.y = 0.0;
    var_x = obstacle_.var_x;
    var_y = obstacle_.var_y;

    const size_t n = position_history_.size();
    if (n < 2) {
      mean_pos = obstacle_.center;
      return;
    }

    for (const auto& p : position_history_) {
      mean_pos.x += p.x;
      mean_pos.y += p.y;
    }
    mean_pos.x /= static_cast<double>(n);
    mean_pos.y /= static_cast<double>(n);

    double sx = 0.0, sy = 0.0;
    for (const auto& p : position_history_) {
      const double dx = p.x - mean_pos.x;
      const double dy = p.y - mean_pos.y;
      sx += dx*dx;
      sy += dy*dy;
    }
    var_x = sx / static_cast<double>(n - 1);
    var_y = sy / static_cast<double>(n - 1);
}

  static void setSamplingTime(double tp) { s_sampling_time_ = tp; }
  static void setCounterSize(int size) { s_fade_counter_size_ = size; }
  static void setCovariances(double process_var, double process_rate_var, double measurement_var) {
    s_process_variance_ = process_var;
    s_process_variance_dynamic_ = process_var * 5.0;  // 5x per ostacoli dinamici
    s_process_rate_variance_ = process_rate_var;
    s_measurement_variance_ = measurement_var;
  }
  static void setFadeVarianceRate(double rate) { s_fade_variance_rate_ = rate; }

  bool hasFaded() const { return (fade_counter_ <= 0); }
  bool isFading() const { return (fade_counter_ <= s_fade_counter_size_ - 3); }
  int getId() const { return id_; }
  int getAge() const { return age_; }
  void assignNewId() { id_ = s_next_id_++; }
  const CircleObstacle& getObstacle() const { return obstacle_; }
  const KalmanFilter& getKFx() const { return kf_x_; }
  const KalmanFilter& getKFy() const { return kf_y_; }
  const KalmanFilter& getKFr() const { return kf_r_; }

private:
  void recomputeQ(double sa2) {
    const double dt = s_sampling_time_;
    const double q00 = sa2 * std::pow(dt, 3) / 3.0;
    const double q01 = sa2 * std::pow(dt, 2) / 2.0;
    const double q11 = sa2 * dt;

    kf_x_.Q(0,0)=q00; kf_x_.Q(0,1)=q01;
    kf_x_.Q(1,0)=q01; kf_x_.Q(1,1)=q11;

    kf_y_.Q(0,0)=q00; kf_y_.Q(0,1)=q01;
    kf_y_.Q(1,0)=q01; kf_y_.Q(1,1)=q11;
  }

  void initKF() {
    position_history_.clear();

    // --- x, y: CV model [p, v] ---
    kf_x_.A(0, 1) = s_sampling_time_;
    kf_y_.A(0, 1) = s_sampling_time_;

    kf_x_.C(0, 0) = 1.0;
    kf_y_.C(0, 0) = 1.0;

    // --- r: scalar model [r] (no derivative) ---
    kf_r_.A(0, 0) = 1.0;   // identity (1x1)
    kf_r_.C(0, 0) = 1.0;

    // Initialize R from running average if available
    if (s_avg_R_initialized_) {
      kf_x_.R(0, 0) = std::max(1e-6, s_avg_Rx_);
      kf_y_.R(0, 0) = std::max(1e-6, s_avg_Ry_);
      kf_r_.R(0, 0) = std::max(1e-6, s_avg_Rr_);
    } else {
      kf_x_.R(0, 0) = std::max(1e-6, s_measurement_variance_);
      kf_y_.R(0, 0) = std::max(1e-6, s_measurement_variance_);
      kf_r_.R(0, 0) = std::max(1e-6, s_measurement_variance_);
    }
    ewma_Rr_ = kf_r_.R(0, 0);  // init EWMA for radius R

    // Process noise for x, y: CV + white-noise acceleration
    const double dt  = s_sampling_time_;
    const double sa2 = s_process_variance_;

    const double q00 = sa2 * std::pow(dt, 3) / 3.0;
    const double q01 = sa2 * std::pow(dt, 2) / 2.0;
    const double q11 = sa2 * dt;

    kf_x_.Q(0,0)=q00; kf_x_.Q(0,1)=q01;
    kf_x_.Q(1,0)=q01; kf_x_.Q(1,1)=q11;

    kf_y_.Q(0,0)=q00; kf_y_.Q(0,1)=q01;
    kf_y_.Q(1,0)=q01; kf_y_.Q(1,1)=q11;

    // Process noise for radius: small random walk (obstacles don't change size)
    kf_r_.Q(0, 0) = 1e-6 * dt;

    // Init states
    kf_x_.q_pred(0) = obstacle_.center.x;
    kf_y_.q_pred(0) = obstacle_.center.y;
    kf_r_.q_pred(0) = obstacle_.radius;

    kf_x_.q_pred(1) = obstacle_.velocity.x;
    kf_y_.q_pred(1) = obstacle_.velocity.y;

    kf_x_.q_est = kf_x_.q_pred;
    kf_y_.q_est = kf_y_.q_pred;
    kf_r_.q_est = kf_r_.q_pred;

    const double sigma_v0 = 0.1;
    kf_x_.P(1,1) = sigma_v0 * sigma_v0;
    kf_y_.P(1,1) = sigma_v0 * sigma_v0;

    const double sigma_r0 = 0.03;
    kf_r_.P(0,0) = sigma_r0 * sigma_r0;

    // Initialize output variance
    obstacle_.var_x  = kf_x_.P(0,0);
    obstacle_.var_y  = kf_y_.P(0,0);
    obstacle_.var_r  = kf_r_.P(0,0) + kf_r_.R(0,0);  // S = P + R (innovation variance)
    obstacle_.var_vx = kf_x_.P(1,1);
    obstacle_.var_vy = kf_y_.P(1,1);

    position_history_.push_back(obstacle_.center);
  }

  int id_;
  CircleObstacle obstacle_;
  KalmanFilter kf_x_, kf_y_, kf_r_;

  std::deque<geometry_msgs::Point> position_history_;
  int fade_counter_;
  int dynamic_counter_;
  int age_;
  bool is_static_confirmed_;
  double ewma_Rr_ = 1e-4;  // EWMA of radius measurement variance

  static int s_next_id_;
  static int s_fade_counter_size_;
  static double s_sampling_time_;
  static double s_process_variance_;
  static double s_process_variance_dynamic_;
  static double s_process_rate_variance_;
  static double s_measurement_variance_;
  static double s_fade_variance_rate_;

  // Running average of R across all tracked obstacles
  static double s_avg_Rx_;
  static double s_avg_Ry_;
  static double s_avg_Rr_;
  static bool   s_avg_R_initialized_;
};

} // namespace obstacle_detector
