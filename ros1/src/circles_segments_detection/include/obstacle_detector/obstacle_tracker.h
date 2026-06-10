/*
 * Software License Agreement (BSD License)
 *
 * Copyright (c) 2017, Poznan University of Technology
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the Poznan University of Technology nor the names
 *       of its contributors may be used to endorse or promote products
 *       derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

/*
 * Author: Mateusz Przybyla
 */

#pragma once

#include <list>
#include <string>
#include <ros/ros.h>
#include <armadillo>
#include <std_srvs/Empty.h>
#include <nav_msgs/Odometry.h>
#include <obstacle_detector/Obstacles.h>

#include "obstacle_detector/utilities/tracked_obstacle.h"
#include "obstacle_detector/utilities/math_utilities.h"

namespace obstacle_detector
{


struct UntrackedEntry {
  CircleObstacle ob;        // current (latest) observation
  CircleObstacle prev_ob;   // previous observation (for motion coherence)
  CircleObstacle first_ob;  // first observation (for velocity bootstrap)
  double first_dist_to_robot;
  int match_count;
  UntrackedEntry(const CircleObstacle& o, double dist_to_robot)
    : ob(o), prev_ob(o), first_ob(o), first_dist_to_robot(dist_to_robot), match_count(1) {}
};

struct SegmentTrack {
  geometry_msgs::Point mean_first;
  geometry_msgs::Point mean_last;

  double M2_first_x;
  double M2_first_y;
  double M2_last_x;
  double M2_last_y;
  int    count;
  int    fade_counter;

  // “process noise” per frame sullo scarto ortogonale
  double process_var;

  SegmentTrack(const obstacle_detector::SegmentObstacle &s,
               double process_var_in = 0.0)
    : M2_first_x(0.0)
    , M2_first_y(0.0)
    , M2_last_x(0.0)
    , M2_last_y(0.0)
    , count(0)
    , fade_counter(0)
    , process_var(process_var_in)
  {
    mean_first = s.first_point;
    mean_last  = s.last_point;
    update(s);
  }

  void update(const obstacle_detector::SegmentObstacle &s) {
    // reset fade quando lo rivedo
    fade_counter = 0;
    ++count;

    // Welford per first
    double dx_f = s.first_point.x - mean_first.x;
    double dy_f = s.first_point.y - mean_first.y;
    mean_first.x += dx_f / count;
    mean_first.y += dy_f / count;
    M2_first_x   += dx_f * (s.first_point.x - mean_first.x);
    M2_first_y   += dy_f * (s.first_point.y - mean_first.y);

    // Welford per last
    double dx_l = s.last_point.x - mean_last.x;
    double dy_l = s.last_point.y - mean_last.y;
    mean_last.x += dx_l / count;
    mean_last.y += dy_l / count;
    M2_last_x   += dx_l * (s.last_point.x - mean_last.x);
    M2_last_y   += dy_l * (s.last_point.y - mean_last.y);
  }

  void incFade() {
    ++fade_counter;
  }

  double computeVarD() const {
    if (count <= 1)
      return process_var * fade_counter;   // “var minima” se ho solo 1 misura

    double var_fx = M2_first_x / static_cast<double>(count - 1);
    double var_fy = M2_first_y / static_cast<double>(count - 1);
    double var_lx = M2_last_x  / static_cast<double>(count - 1);
    double var_ly = M2_last_y  / static_cast<double>(count - 1);

    double dx = mean_last.x - mean_first.x;
    double dy = mean_last.y - mean_first.y;
    double L  = std::sqrt(dx*dx + dy*dy);

    double base_var;
    if (L > 1e-6) {
      double nx = -dy / L;
      double ny =  dx / L;

      double var_first_normal = nx*nx*var_fx + ny*ny*var_fy;
      double var_last_normal  = nx*nx*var_lx + ny*ny*var_ly;

      base_var = std::max(var_first_normal, var_last_normal);
    } else {
      // segmento degenerato
      base_var = std::max(var_fx + var_fy, var_lx + var_ly);
    }

    // aggiungo processo: più frame non visti, più cresce
    return base_var + process_var * fade_counter;
  }
};


class ObstacleTracker {
public:
  ObstacleTracker(ros::NodeHandle& nh, ros::NodeHandle& nh_local);
  ~ObstacleTracker();

private:
  bool updateParams(std_srvs::Empty::Request& req, std_srvs::Empty::Response& res);
  void timerCallback(const ros::TimerEvent&);
  void obstaclesCallback(const obstacle_detector::Obstacles::ConstPtr new_obstacles);

  void initialize() { std_srvs::Empty empt; updateParams(empt.request, empt.response); }

  double obstacleCostFunction(const CircleObstacle& new_obstacle, const CircleObstacle& old_obstacle);
  void calculateCostMatrix(const std::vector<CircleObstacle>& new_obstacles, arma::mat& cost_matrix);
  void calculateRowMinIndices(const arma::mat& cost_matrix, std::vector<int>& row_min_indices);
  void calculateColMinIndices(const arma::mat& cost_matrix, std::vector<int>& col_min_indices);

  bool fusionObstacleUsed(const int idx, const std::vector<int>& col_min_indices, const std::vector<int>& used_new, const std::vector<int>& used_old);
  bool fusionObstaclesCorrespond(const int idx, const int jdx, const std::vector<int>& col_min_indices, const std::vector<int>& used_old);
  bool fissionObstacleUsed(const int idx, const int T, const std::vector<int>& row_min_indices, const std::vector<int>& used_new, const std::vector<int>& used_old);
  bool fissionObstaclesCorrespond(const int idx, const int jdx, const std::vector<int>& row_min_indices, const std::vector<int>& used_new);

  void fuseObstacles(const std::vector<int>& fusion_indices, const std::vector<int>& col_min_indices,
                     std::vector<TrackedObstacle>& new_tracked, const Obstacles::ConstPtr& new_obstacles);
  void fissureObstacle(const std::vector<int>& fission_indices, const std::vector<int>& row_min_indices,
                       std::vector<TrackedObstacle>& new_tracked, const Obstacles::ConstPtr& new_obstacles);

  void updateObstacles();
  void publishObstacles();

  ros::NodeHandle nh_;
  ros::NodeHandle nh_local_;

  ros::Subscriber obstacles_sub_;
  ros::Subscriber odom_sub_;
  ros::Publisher obstacles_pub_;
  ros::ServiceServer params_srv_;
  ros::Timer timer_;

  void odomCallback(const nav_msgs::Odometry::ConstPtr& msg);
  double robot_omega_{0.0};
  double robot_x_{0.0};
  double robot_y_{0.0};
  double p_omega_threshold_{0.3};  // rad/s: above this, suppress dynamic classification
  double p_maha_threshold_{5.0};   // Mahalanobis^2 threshold for dynamic classification
  double p_close_promote_dist_{3.5}; // m: if first seen closer than this, promote faster and allow dynamic bootstrap
  int p_close_dynamic_promote_measures_{3};  // total measurements needed for close-range dynamic bootstrap

  // double radius_margin_;
  obstacle_detector::Obstacles obstacles_;

  std::vector<TrackedObstacle> tracked_obstacles_;
  std::vector<UntrackedEntry> untracked_obstacles_;
  std::vector<SegmentTrack> segment_tracks_;


  // Parameters
  bool p_active_;
  bool p_copy_segments_;

  double p_tracking_duration_;
  double p_loop_rate_;
  double p_sampling_time_;
  double p_sensor_rate_;
  double p_min_correspondence_cost_;
  double p_std_correspondence_dev_;
  double p_process_variance_;
  double p_process_rate_variance_;
  double p_measurement_variance_;
  double p_segment_process_var_;
  double p_fade_limit_;


  std::string p_frame_id_;
  std::string p_odom_topic_;
};

} // namespace obstacle_detector
