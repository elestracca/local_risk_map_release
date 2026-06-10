
#include "obstacle_detector/obstacle_tracker.h"
#include "obstacle_detector/utilities/segment.h"
#include "obstacle_detector/utilities/point.h"
#include <cmath>
#include <set>

using namespace obstacle_detector;
using namespace arma;
using namespace std;

// --- Ring/contour consistency score for circle detections --------------------
// Returns a score in [0,1]. 1 => very consistent contours, 0 => inconsistent.
// We compare circles as *rings* (contours) by sampling points on each circle and
// checking radial error w.r.t. the other circle. This is robust to
// center/radius compensation and works well for partial-arc circle fits.
static double contourRingScore(const obstacle_detector::CircleObstacle& a,
                               const obstacle_detector::CircleObstacle& b,
                               const double thickness_m,
                               const int samples) {
  if (samples <= 0) return 0.0;
  if (a.radius <= 1e-6 || b.radius <= 1e-6) return 0.0;

  const double t = std::max(1e-6, thickness_m);

  auto one_way = [&](const obstacle_detector::CircleObstacle& src,
                     const obstacle_detector::CircleObstacle& dst) -> double {
    int ok = 0;
    for (int i = 0; i < samples; ++i) {
      const double ang = 2.0 * M_PI * static_cast<double>(i) / static_cast<double>(samples);
      const double px = src.center.x + src.radius * std::cos(ang);
      const double py = src.center.y + src.radius * std::sin(ang);

      const double dx = px - dst.center.x;
      const double dy = py - dst.center.y;
      const double d  = std::sqrt(dx*dx + dy*dy);

      const double radial_err = std::fabs(d - dst.radius);
      if (radial_err <= t) ++ok;
    }
    return static_cast<double>(ok) / static_cast<double>(samples);
  };

  const double s1 = one_way(a, b);
  const double s2 = one_way(b, a);
  const double s  = 0.5 * (s1 + s2);

  // Numerical safety
  if (s < 0.0) return 0.0;
  if (s > 1.0) return 1.0;
  return s;
}

// Defaults can be overridden via ROS params (see updateParams()).
static double g_ring_thickness_m = 0.05;  // [m] base ring thickness
static int    g_ring_samples     = 48;    // number of contour samples

static double pointDistance(const geometry_msgs::Point& a, const geometry_msgs::Point& b) {
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  return std::sqrt(dx * dx + dy * dy);
}

static bool hasCoherentBootstrapVelocity(const obstacle_detector::CircleObstacle& first_ob,
                                         const obstacle_detector::CircleObstacle& prev_ob,
                                         const obstacle_detector::CircleObstacle& current_ob,
                                         const double sampling_time) {
  if (sampling_time <= 0.0) return false;

  const double step1 = pointDistance(first_ob.center, prev_ob.center);
  const double step2 = pointDistance(prev_ob.center, current_ob.center);
  const double total_path = step1 + step2;
  const double net_disp = pointDistance(first_ob.center, current_ob.center);

  if (net_disp < 0.1 || total_path > 1.5 * net_disp) return false;

  const double v1 = step1 / sampling_time;
  const double v2 = step2 / sampling_time;
  return (v1 >= 0.12 && v1 <= 1.0 && v2 >= 0.12 && v2 <= 1.0);
}

// struct UntrackedEntry {
// CircleObstacle ob;
// int age;
// int last_seen;
// UntrackedEntry(const CircleObstacle& o) : ob(o), age(1), last_seen(0) {}
// };





ObstacleTracker::ObstacleTracker(ros::NodeHandle& nh, ros::NodeHandle& nh_local) : nh_(nh), nh_local_(nh_local) {
  p_active_ = false;

  timer_ = nh_.createTimer(ros::Duration(1.0), &ObstacleTracker::timerCallback, this, false, false);
  params_srv_ = nh_local_.advertiseService("params", &ObstacleTracker::updateParams, this);

  initialize();
}

ObstacleTracker::~ObstacleTracker() {
  nh_local_.deleteParam("active");
  nh_local_.deleteParam("copy_segments");

  nh_local_.deleteParam("loop_rate");
  nh_local_.deleteParam("tracking_duration");
  nh_local_.deleteParam("min_correspondence_cost");
  nh_local_.deleteParam("std_correspondence_dev");
  nh_local_.deleteParam("process_variance");
  nh_local_.deleteParam("process_rate_variance");
  nh_local_.deleteParam("measurement_variance");
  nh_local_.deleteParam("close_dynamic_promote_measures");

  nh_local_.deleteParam("frame_id");
}

bool ObstacleTracker::updateParams(std_srvs::Empty::Request &req, std_srvs::Empty::Response &res) {
  bool prev_active = p_active_;

  nh_local_.param<bool>("active", p_active_, true);
  nh_local_.param<bool>("copy_segments", p_copy_segments_, true);

  nh_local_.param<double>("sensor_rate", p_sensor_rate_, 12.5);  // merged_laser default
  nh_local_.param<double>("loop_rate", p_loop_rate_, p_sensor_rate_);
  p_sampling_time_ = 1.0 / p_loop_rate_;

  nh_local_.param<double>("tracking_duration", p_tracking_duration_, 0.5);
  nh_local_.param<double>("min_correspondence_cost", p_min_correspondence_cost_, 0.6);
  nh_local_.param<double>("std_correspondence_dev", p_std_correspondence_dev_, 0.5); // increased from 0.3 for stability
  nh_local_.param<double>("process_variance", p_process_variance_, 0.01);
  nh_local_.param<double>("process_rate_variance", p_process_rate_variance_, 0.01);
  nh_local_.param<double>("p_segment_process_var_", p_segment_process_var_, 0.01);
  nh_local_.param<double>("measurement_variance", p_measurement_variance_, 0.01);
  nh_local_.param<double>("ring_thickness", g_ring_thickness_m, 0.05);
  nh_local_.param<int>("ring_samples", g_ring_samples, 48);
  nh_local_.param<double>("fade_limit", p_fade_limit_, 5);


  nh_local_.param<string>("frame_id", p_frame_id_, string("darko/odom"));
  obstacles_.header.frame_id = p_frame_id_;

  TrackedObstacle::setSamplingTime(p_sampling_time_);
  TrackedObstacle::setCounterSize(static_cast<int>(p_loop_rate_ * p_tracking_duration_));
  TrackedObstacle::setCovariances(p_process_variance_, p_process_rate_variance_, p_measurement_variance_);

  timer_.setPeriod(ros::Duration(p_sampling_time_), false);

  if (std::fabs(p_loop_rate_ - p_sensor_rate_) > 1e-3) {
    // ROS_WARN_STREAM("[ObstacleTracker] loop_rate (" << p_loop_rate_ << " Hz) != sensor_rate (" << p_sensor_rate_
    //                 << " Hz). Consider setting loop_rate=sensor_rate to avoid timing-induced innovations.");
  }

  nh_local_.param<double>("omega_threshold", p_omega_threshold_, 0.3);
  nh_local_.param<double>("mahalanobis_threshold", p_maha_threshold_, 5.0);
  nh_local_.param<std::string>("odom_topic", p_odom_topic_, std::string("/darko/robotnik_base_control/odom"));
  nh_local_.param<double>("close_promote_dist", p_close_promote_dist_, 3.5);
  nh_local_.param<int>("close_dynamic_promote_measures", p_close_dynamic_promote_measures_, 3);

  if (p_active_ != prev_active) {
    if (p_active_) {
      obstacles_sub_ = nh_.subscribe("raw_obstacles", 10, &ObstacleTracker::obstaclesCallback, this);
      odom_sub_ = nh_.subscribe(p_odom_topic_, 10, &ObstacleTracker::odomCallback, this);
      obstacles_pub_ = nh_.advertise<obstacle_detector::Obstacles>("tracked_obstacles", 10);
      timer_.start();
    }
    else {
      // Send empty message
      obstacle_detector::ObstaclesPtr obstacles_msg(new obstacle_detector::Obstacles);
      obstacles_msg->header.frame_id = obstacles_.header.frame_id;
      obstacles_msg->header.stamp = ros::Time::now();
      obstacles_pub_.publish(obstacles_msg);

      obstacles_sub_.shutdown();
      obstacles_pub_.shutdown();

      tracked_obstacles_.clear();
      untracked_obstacles_.clear();

      timer_.stop();
    }
  }

  return true;
}

void ObstacleTracker::timerCallback(const ros::TimerEvent&) {
  updateObstacles();
  publishObstacles();
}

void ObstacleTracker::obstaclesCallback(const obstacle_detector::Obstacles::ConstPtr new_obstacles) {
  // if (new_obstacles->circles.size() > 0)
  //   radius_margin_ = new_obstacles->circles[0].radius - new_obstacles->circles[0].true_radius;

  if (p_copy_segments_) {
    const auto& new_segments = new_obstacles->segments;
    const int Ns = new_segments.size();
    const int Ts = segment_tracks_.size();  // numero di segments prima di questo update

    obstacles_.segments.clear();
    obstacles_.segments.reserve(Ns + Ts);  // spazio anche per eventuali ghost segments

    std::vector<bool> track_used(Ts, false);
    const double assoc_threshold = p_min_correspondence_cost_;

  for (int i = 0; i < Ns; ++i) {
    const auto& s = new_segments[i];
    const geometry_msgs::Point& p1 = s.first_point;
    const geometry_msgs::Point& p2 = s.last_point;

    int    best_idx  = -1;
    double best_cost = std::numeric_limits<double>::infinity();

    // pesi per la metrica geometrica
    const double w_center = 1.0;   // peso distanza fra centri
    const double w_orth   = 3.0;   // peso scarto ortogonale
    const double w_theta  = 0.5;   // peso termine angolare (metri per radiante)

    // quanto la varianza allarga il gate (in metri)
    const double k_gate   = 1.0;

    // centro del segmento osservato
    const double cx  = 0.5 * (p1.x + p2.x);
    const double cy  = 0.5 * (p1.y + p2.y);

    for (int t = 0; t < Ts; ++t) {
      const SegmentTrack& st = segment_tracks_[t];

      // centro del segmento del track
      const double cxt = 0.5 * (st.mean_first.x + st.mean_last.x);
      const double cyt = 0.5 * (st.mean_first.y + st.mean_last.y);

      // distanza tra i centri (m)
      const double d_center = std::hypot(cx - cxt, cy - cyt);

      // geometria del segmento medio del track
      const double dx = st.mean_last.x - st.mean_first.x;
      const double dy = st.mean_last.y - st.mean_first.y;
      const double L  = std::sqrt(dx*dx + dy*dy);

      double d_orth  = 0.0;
      double ang_term = 0.0;

      if (L > 1e-6) {
        // versore lungo il segmento (non usato direttamente, ma per chiarezza)
        // double tx = dx / L;
        // double ty = dy / L;

        // versore normale al segmento
        const double nx = -dy / L;
        const double ny =  dx / L;

        // scarti ortogonali dei due estremi osservati rispetto alla retta del track
        const double r1 = nx * (p1.x - st.mean_first.x) + ny * (p1.y - st.mean_first.y);
        const double r2 = nx * (p2.x - st.mean_first.x) + ny * (p2.y - st.mean_first.y);

        // scarto ortogonale medio (m)
        d_orth = 0.5 * (std::abs(r1) + std::abs(r2));

        // differenza di angolo (rad)
        const double theta_s = std::atan2(p2.y - p1.y, p2.x - p1.x);
        const double theta_t = std::atan2(dy, dx);
        double dtheta = theta_s - theta_t;
        while (dtheta >  M_PI) dtheta -= 2.0 * M_PI;
        while (dtheta < -M_PI) dtheta += 2.0 * M_PI;

        // termine angolare in metri (L * |dtheta|)
        ang_term = L * std::abs(dtheta);
      } else {
        // segmento del track degenerato: usiamo solo distanza fra centri
        d_orth   = 0.0;
        ang_term = 0.0;
      }

      // costo puramente geometrico (in metri)
      const double cost = w_center * d_center +
                          w_orth   * d_orth   +
                          w_theta  * ang_term;

      // gate dinamico basato su var_d, ma sempre in metri
      double var_d = st.computeVarD();   // m^2
      if (var_d < 0.0)
        var_d = 0.0;

      const double gate = assoc_threshold + k_gate * std::sqrt(var_d);  // m

      // il track è candidabile solo se sta entro il suo gate
      if (cost < gate && cost < best_cost) {
        best_cost = cost;
        best_idx  = t;
      }
    }

      double var_d = 0.0;

      int idx_used = best_idx;
      if (best_idx >= 0) {
        segment_tracks_[best_idx].update(s);
        track_used[best_idx] = true;
        var_d = segment_tracks_[best_idx].computeVarD();
      } else {
        segment_tracks_.emplace_back(s, p_segment_process_var_);
        idx_used = static_cast<int>(segment_tracks_.size()) - 1;
        track_used.push_back(true);
        var_d = segment_tracks_[idx_used].computeVarD();
      }

      obstacle_detector::SegmentObstacle seg_out = s;
      seg_out.first_point = segment_tracks_[idx_used].mean_first;
      seg_out.last_point  = segment_tracks_[idx_used].mean_last;
      seg_out.var_d = var_d;

      if (segment_tracks_[idx_used].count >= 3) {
        obstacles_.segments.push_back(seg_out);
      }
    }

    const int fade_limit = static_cast<int>(p_fade_limit_);

    // aggiorna fade per i track "vecchi" non osservati in questo ciclo
    for (int t = 0; t < Ts; ++t) {
      if (!track_used[t]) {
        segment_tracks_[t].incFade();
      }
    }

    // pubblica anche i segmenti non osservati (ghost) ancora entro fade_limit
    for (int t = 0; t < Ts; ++t) {
      const SegmentTrack& st = segment_tracks_[t];
      if (!track_used[t] && st.fade_counter <= fade_limit) {
        obstacle_detector::SegmentObstacle seg_pred;
        seg_pred.first_point = st.mean_first;
        seg_pred.last_point  = st.mean_last;
        seg_pred.var_d       = st.computeVarD();  // include già process_var * fade_counter
        obstacles_.segments.push_back(seg_pred);
      }
    }

    // cancella i track troppo vecchi
    segment_tracks_.erase(
        std::remove_if(segment_tracks_.begin(), segment_tracks_.end(),
                      [fade_limit](const SegmentTrack& st) {
                        return st.fade_counter > fade_limit;
                      }),
        segment_tracks_.end());
  }

  int N = new_obstacles->circles.size();
  int T = tracked_obstacles_.size();
  int U = untracked_obstacles_.size();

  if (T + U == 0) {
    untracked_obstacles_.clear();
    for (const auto& c : new_obstacles->circles) {
      const double dx_rob = c.center.x - robot_x_;
      const double dy_rob = c.center.y - robot_y_;
      const double dist_to_robot = std::sqrt(dx_rob*dx_rob + dy_rob*dy_rob);
      untracked_obstacles_.emplace_back(c, dist_to_robot);
    }
    return;
  }

  mat cost_matrix;
  calculateCostMatrix(new_obstacles->circles, cost_matrix);

  vector<int> row_min_indices;
  calculateRowMinIndices(cost_matrix, row_min_indices);

  vector<int> col_min_indices;
  calculateColMinIndices(cost_matrix, col_min_indices);

  vector<int> used_old_obstacles;
  vector<int> used_new_obstacles;

  vector<TrackedObstacle> new_tracked_obstacles;
  vector<UntrackedEntry> new_untracked_obstacles;

  
  // Check for fusion (only tracked obstacles)
  for (int i = 0; i < T-1; ++i) {
    if (fusionObstacleUsed(i, col_min_indices, used_new_obstacles, used_old_obstacles))
      continue;

    vector<int> fusion_indices;
    fusion_indices.push_back(i);

    for (int j = i+1; j < T; ++j) {
      if (fusionObstaclesCorrespond(i, j, col_min_indices, used_old_obstacles))
        fusion_indices.push_back(j);
    }

    if (fusion_indices.size() > 1) {
      fuseObstacles(fusion_indices, col_min_indices, new_tracked_obstacles, new_obstacles);

      // Mark used old and new obstacles
      used_old_obstacles.insert(used_old_obstacles.end(), fusion_indices.begin(), fusion_indices.end());
      used_new_obstacles.push_back(col_min_indices[i]);
    }
  }
  /*
  // Check for fission (only tracked obstacles)
  for (int i = 0; i < N-1; ++i) {
    if (fissionObstacleUsed(i, T, row_min_indices, used_new_obstacles, used_old_obstacles))
      continue;

    vector<int> fission_indices;
    fission_indices.push_back(i);

    for (int j = i+1; j < N; ++j) {
      if (fissionObstaclesCorrespond(i, j, row_min_indices, used_new_obstacles))
        fission_indices.push_back(j);
    }

    if (fission_indices.size() > 1) {
      fissureObstacle(fission_indices, row_min_indices, new_tracked_obstacles, new_obstacles);

      // Mark used old and new obstacles
      used_old_obstacles.push_back(row_min_indices[i]);
      used_new_obstacles.insert(used_new_obstacles.end(), fission_indices.begin(), fission_indices.end());
    }
  }
  */

  // Check for other possibilities
  for (int n = 0; n < N; ++n) {
    if (find(used_new_obstacles.begin(), used_new_obstacles.end(), n) != used_new_obstacles.end())
      continue;

    if (row_min_indices[n] == -1) {
      const double dx_rob = new_obstacles->circles[n].center.x - robot_x_;
      const double dy_rob = new_obstacles->circles[n].center.y - robot_y_;
      const double dist_to_robot = std::sqrt(dx_rob*dx_rob + dy_rob*dy_rob);
      new_untracked_obstacles.emplace_back(new_obstacles->circles[n], dist_to_robot);
    }
    else if (find(used_old_obstacles.begin(), used_old_obstacles.end(), row_min_indices[n]) == used_old_obstacles.end()) {
      if (row_min_indices[n] >= 0 && row_min_indices[n] < T) {
        tracked_obstacles_[row_min_indices[n]].correctState(new_obstacles->circles[n]);
      }
      else if (row_min_indices[n] >= T) {
        int u_idx = row_min_indices[n] - T;
        UntrackedEntry& entry = untracked_obstacles_[u_idx];
        entry.prev_ob = entry.ob;
        entry.ob = new_obstacles->circles[n];  // update position
        entry.match_count++;

        // Se visti per la prima volta da vicino (<close_promote_dist_) li promuoviamo più in fretta
        const int promote_threshold = (entry.first_dist_to_robot < p_close_promote_dist_) ? 1 : 2;

        if (entry.match_count >= promote_threshold) {
          // Promoted to tracked after 2-3 total observations depending on first-seen distance.
          // Bootstrap velocity from actual observed displacement:
          // v = (current_pos - first_pos) / (match_count * dt)
          const double elapsed = entry.match_count * p_sampling_time_;
          const double boot_vx = (new_obstacles->circles[n].center.x - entry.first_ob.center.x) / elapsed;
          const double boot_vy = (new_obstacles->circles[n].center.y - entry.first_ob.center.y) / elapsed;

          CircleObstacle init_ob = entry.ob;
          init_ob.velocity.x = boot_vx;
          init_ob.velocity.y = boot_vy;
          TrackedObstacle to(init_ob);
          to.correctState(new_obstacles->circles[n]);

          const bool close_range_bootstrap =
              entry.first_dist_to_robot < p_close_promote_dist_ &&
              entry.match_count >= p_close_dynamic_promote_measures_ &&
              hasCoherentBootstrapVelocity(entry.first_ob, entry.prev_ob, entry.ob, p_sampling_time_);

          if (close_range_bootstrap) {
            to.updateDynamicCounter(true);
            to.updateDynamicCounter(true);
            to.updateDynamicCounter(true);
            to.updateDynamicCounter(true);
          }

          // ROS_INFO("[ObstacleTracker] Nuovo cerchio rilevato ID=%d pos=(%.3f, %.3f) r=%.3f vboot=(%.2f, %.2f)",
          //          to.getId(), to.getObstacle().center.x, to.getObstacle().center.y, to.getObstacle().radius,
          //          boot_vx, boot_vy);
          new_tracked_obstacles.push_back(to);
        } else {
          // Keep as untracked, needs more consecutive matches
          new_untracked_obstacles.push_back(entry);
        }
      }

      used_new_obstacles.push_back(n);
    }
  }

  // --- Fix 3: Freeze tracked circles that lost correspondence but overlap with segments ---
  // Build set of tracked indices that were matched or used
  std::set<int> matched_or_used(used_old_obstacles.begin(), used_old_obstacles.end());
  for (int n = 0; n < N; ++n) {
    if (row_min_indices[n] >= 0 && row_min_indices[n] < T)
      matched_or_used.insert(row_min_indices[n]);
  }

  for (int t = 0; t < T; ++t) {
    if (matched_or_used.count(t)) continue;  // was matched, skip

    const CircleObstacle& ob = tracked_obstacles_[t].getObstacle();
    Point c_center(ob.center.x, ob.center.y);

    for (const auto& seg : obstacles_.segments) {
      Point p1(seg.first_point.x, seg.first_point.y);
      Point p2(seg.last_point.x, seg.last_point.y);
      Segment s_temp(p1, p2);

      if (s_temp.trueDistanceTo(c_center) < ob.radius + 0.15) {
        // Segment overlaps this tracked circle — self-correct to freeze in place
        CircleObstacle frozen = ob;
        frozen.velocity.x = 0.0;
        frozen.velocity.y = 0.0;
        tracked_obstacles_[t].correctState(frozen);
        break;
      }
    }
  }

  // Remove tracked obstacles that are no longer existent due to fusion or fission and insert new ones
  // Sort in descending order to remove from back of the list
  sort(used_old_obstacles.rbegin(), used_old_obstacles.rend());
  for (int idx : used_old_obstacles)
    tracked_obstacles_.erase(tracked_obstacles_.begin() + idx);

  tracked_obstacles_.insert(tracked_obstacles_.end(), new_tracked_obstacles.begin(), new_tracked_obstacles.end());

  // Remove old untracked obstacles and save new ones
  untracked_obstacles_.clear();
  untracked_obstacles_.assign(new_untracked_obstacles.begin(), new_untracked_obstacles.end());
}

double ObstacleTracker::obstacleCostFunction(const CircleObstacle& new_obstacle, const CircleObstacle& old_obstacle) {
  mat distribution = mat(2, 2).zeros();
  vec relative_position = vec(2).zeros();

  double cost = 0.0;
  double penalty = 1.0;
  double tp = 1.0 / p_sensor_rate_;

  double direction = atan2(old_obstacle.velocity.y, old_obstacle.velocity.x);

  geometry_msgs::Point new_center = transformPoint(new_obstacle.center, 0.0, 0.0, -direction);
  geometry_msgs::Point old_center = transformPoint(old_obstacle.center, 0.0, 0.0, -direction);

  distribution(0, 0) = pow(p_std_correspondence_dev_, 2.0) + squaredLength(old_obstacle.velocity) * pow(tp, 2.0);
  distribution(1, 1) = pow(p_std_correspondence_dev_, 2.0);

  relative_position(0) = new_center.x - old_center.x - tp * length(old_obstacle.velocity);
  relative_position(1) = new_center.y - old_center.y;

  cost = sqrt(pow(new_obstacle.center.x - old_obstacle.center.x, 2.0) + pow(new_obstacle.center.y - old_obstacle.center.y, 2.0) + pow(new_obstacle.radius - old_obstacle.radius, 2.0));

  mat dist_inv = inv(distribution);
  mat a = -0.5 * trans(relative_position) * dist_inv * relative_position;
  penalty = exp(a(0, 0));

  // TODO: Check values for cost/penalty in common situations
  // return cost / penalty;
  return cost / penalty;
}
  
void ObstacleTracker::calculateCostMatrix(const vector<CircleObstacle>& new_obstacles, mat& cost_matrix) {
  /*
   * Cost between two obstacles represents their difference.
   * The bigger the cost, the less similar they are.
   * N rows of cost_matrix represent new obstacles.
   * T+U columns of cost matrix represent old tracked and untracked obstacles.
   */
  int N = new_obstacles.size();
  int T = tracked_obstacles_.size();
  int U = untracked_obstacles_.size();

  cost_matrix = mat(N, T + U, fill::zeros);

  for (int n = 0; n < N; ++n) {
    for (int t = 0; t < T; ++t)
      cost_matrix(n, t) = obstacleCostFunction(new_obstacles[n], tracked_obstacles_[t].getObstacle());

    for (int u = 0; u < U; ++u)
      cost_matrix(n, u + T) = obstacleCostFunction(new_obstacles[n], untracked_obstacles_[u].ob);
  }
}

void ObstacleTracker::calculateRowMinIndices(const mat& cost_matrix, vector<int>& row_min_indices) {
  /*
   * Vector of row minimal indices keeps the indices of old obstacles (tracked and untracked)
   * that have the minimum cost related to each of new obstacles, i.e. row_min_indices[n]
   * keeps the index of old obstacle that has the minimum cost with n-th new obstacle.
   */
  int N = cost_matrix.n_rows;
  int T = tracked_obstacles_.size();
  int U = untracked_obstacles_.size();

  row_min_indices.assign(N, -1); // Minimum index -1 means no correspondence has been found

  for (int n = 0; n < N; ++n) {
    double min_cost = p_min_correspondence_cost_;

    for (int t = 0; t < T; ++t) {
      if (cost_matrix(n, t) < min_cost) {
        min_cost = cost_matrix(n, t);
        row_min_indices[n] = t;
      }
    }

    for (int u = 0; u < U; ++u) {
      if (cost_matrix(n, u + T) < min_cost) {
        min_cost = cost_matrix(n, u + T);
        row_min_indices[n] = u + T;
      }
    }
  }
}

void ObstacleTracker::calculateColMinIndices(const mat& cost_matrix, vector<int>& col_min_indices) {
  /*
   * Vector of column minimal indices keeps the indices of new obstacles that has the minimum
   * cost related to each of old (tracked and untracked) obstacles, i.e. col_min_indices[i]
   * keeps the index of new obstacle that has the minimum cost with i-th old obstacle.
   */
  int N = cost_matrix.n_rows;
  int T = tracked_obstacles_.size();
  int U = untracked_obstacles_.size();

  col_min_indices.assign(T + U, -1); // Minimum index -1 means no correspondence has been found

  for (int t = 0; t < T; ++t) {
    double min_cost = p_min_correspondence_cost_;

    for (int n = 0; n < N; ++n) {
      if (cost_matrix(n, t) < min_cost) {
        min_cost = cost_matrix(n, t);
        col_min_indices[t] = n;
      }
    }
  }

  for (int u = 0; u < U; ++u) {
    double min_cost = p_min_correspondence_cost_;

    for (int n = 0; n < N; ++n) {
      if (cost_matrix(n, u + T) < min_cost) {
        min_cost = cost_matrix(n, u + T);
        col_min_indices[u + T] = n;
      }
    }
  }
}

bool ObstacleTracker::fusionObstacleUsed(const int idx, const vector<int> &col_min_indices, const vector<int> &used_new, const vector<int> &used_old) {
  /*
   * This function returns true if:
   * - idx-th old obstacle was already used
   * - obstacle to which idx-th old obstacle corresponds was already used
   * - there is no corresponding obstacle
   */

  return (find(used_old.begin(), used_old.end(), idx) != used_old.end() ||
          find(used_new.begin(), used_new.end(), col_min_indices[idx]) != used_new.end() ||
          col_min_indices[idx] < 0);
}

bool ObstacleTracker::fusionObstaclesCorrespond(const int idx, const int jdx, const vector<int>& col_min_indices, const vector<int>& used_old) {
  /*
   * This function returns true if:
   * - both old obstacles correspond to the same new obstacle
   * - jdx-th old obstacle was not yet used
   */

  return (col_min_indices[idx] == col_min_indices[jdx] &&
          find(used_old.begin(), used_old.end(), jdx) == used_old.end());
}

bool ObstacleTracker::fissionObstacleUsed(const int idx, const int T, const vector<int>& row_min_indices, const vector<int>& used_new, const vector<int>& used_old) {
  /*
   * This function returns true if:
   * - idx-th new obstacle was already used
   * - obstacle to which idx-th new obstacle corresponds was already used
   * - there is no corresponding obstacle
   * - obstacle to which idx-th new obstacle corresponds is untracked
   */

  return (find(used_new.begin(), used_new.end(), idx) != used_new.end() ||
          find(used_old.begin(), used_old.end(), row_min_indices[idx]) != used_old.end() ||
          row_min_indices[idx] < 0 ||
          row_min_indices[idx] >= T);
}

bool ObstacleTracker::fissionObstaclesCorrespond(const int idx, const int jdx, const vector<int>& row_min_indices, const vector<int>& used_new) {
  /*
   * This function returns true if:
   * - both new obstacles correspond to the same old obstacle
   * - jdx-th new obstacle was not yet used
   */

  return (row_min_indices[idx] == row_min_indices[jdx] &&
          find(used_new.begin(), used_new.end(), jdx) == used_new.end());
}

void ObstacleTracker::fuseObstacles(const vector<int>& fusion_indices, const vector<int> &col_min_indices,
                                    vector<TrackedObstacle>& new_tracked, const Obstacles::ConstPtr& new_obstacles) {
  CircleObstacle c;

  double sum_var_x  = 0.0;
  double sum_var_y  = 0.0;
  double sum_var_vx = 0.0;
  double sum_var_vy = 0.0;
  double sum_var_r  = 0.0;

  for (int idx : fusion_indices) {
    c.center.x += tracked_obstacles_[idx].getObstacle().center.x / tracked_obstacles_[idx].getKFx().P(0,0);
    c.center.y += tracked_obstacles_[idx].getObstacle().center.y / tracked_obstacles_[idx].getKFy().P(0,0);
    c.velocity.x += tracked_obstacles_[idx].getObstacle().velocity.x / tracked_obstacles_[idx].getKFx().P(1,1);
    c.velocity.y += tracked_obstacles_[idx].getObstacle().velocity.y / tracked_obstacles_[idx].getKFy().P(1,1);
    c.radius += tracked_obstacles_[idx].getObstacle().radius / tracked_obstacles_[idx].getKFr().P(0,0);

    sum_var_x += 1.0 / tracked_obstacles_[idx].getKFx().P(0,0);
    sum_var_y += 1.0 / tracked_obstacles_[idx].getKFy().P(0,0);
    sum_var_vx += 1.0 / tracked_obstacles_[idx].getKFx().P(1,1);
    sum_var_vy += 1.0 / tracked_obstacles_[idx].getKFy().P(1,1);
    sum_var_r += 1.0 / tracked_obstacles_[idx].getKFr().P(0,0);
  }

  c.center.x /= sum_var_x;
  c.center.y /= sum_var_y;
  c.velocity.x /= sum_var_vx;
  c.velocity.y /= sum_var_vy;
  c.radius /= sum_var_r;

  TrackedObstacle to(c);
  to.correctState(new_obstacles->circles[col_min_indices[fusion_indices.front()]]);
  // for (int i = 0; i < static_cast<int>(p_loop_rate_ / p_sensor_rate_); ++i)
  //   to.updateState();

  // ROS_INFO("[ObstacleTracker] Nuovo cerchio (fusione) ID=%d pos=(%.3f, %.3f) r=%.3f",
  //          to.getId(), to.getObstacle().center.x, to.getObstacle().center.y, to.getObstacle().radius);
  new_tracked.push_back(to);
}

void ObstacleTracker::fissureObstacle(const vector<int>& fission_indices, const vector<int>& row_min_indices,
                                      vector<TrackedObstacle>& new_tracked, const Obstacles::ConstPtr& new_obstacles) {
  // For each new obstacle taking part in fission create a tracked obstacle from the original old one and update it with the new one
  for (int idx : fission_indices) {
    int parent_id = tracked_obstacles_[row_min_indices[idx]].getId();
    TrackedObstacle to = tracked_obstacles_[row_min_indices[idx]];
    to.assignNewId();
    to.correctState(new_obstacles->circles[idx]);
    // for (int i = 0; i < static_cast<int>(p_loop_rate_ / p_sensor_rate_); ++i)
    //   to.updateState();

    // ROS_INFO("[ObstacleTracker] Nuovo cerchio (fissione) ID=%d pos=(%.3f, %.3f) r=%.3f (da ID=%d)",
    //          to.getId(), to.getObstacle().center.x, to.getObstacle().center.y, to.getObstacle().radius,
    //          parent_id);
    new_tracked.push_back(to);
  }
}

void ObstacleTracker::odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
  robot_omega_ = std::fabs(msg->twist.twist.angular.z);
  robot_x_ = msg->pose.pose.position.x;
  robot_y_ = msg->pose.pose.position.y;
}

void ObstacleTracker::updateObstacles() {
  for (int i = 0; i < tracked_obstacles_.size(); ++i) {
    if (!tracked_obstacles_[i].hasFaded())
      tracked_obstacles_[i].predictState();
    else
      tracked_obstacles_.erase(tracked_obstacles_.begin() + i--);
  }
}

void ObstacleTracker::publishObstacles() {
  obstacle_detector::ObstaclesPtr obstacles_msg(new obstacle_detector::Obstacles);

  obstacles_.circles.clear();
  const double v_min       = 0.12; // m/s, soglia minima assoluta
  const double v_max       = 1.0;  // m/s, soglia massima assoluta
  // obstacles_.segments filled in obstaclesCallback()

  for (auto& tracked_obstacle : tracked_obstacles_) {
    CircleObstacle ob = tracked_obstacle.getObstacle();
    ob.true_radius = ob.radius;

    const auto& kf_x = tracked_obstacle.getKFx();
    const auto& kf_y = tracked_obstacle.getKFy();
    const auto& kf_r = tracked_obstacle.getKFr();

    // 0) VARIANZE: S = P + R (innovation variance) per il raggio
    ob.var_x  = kf_x.P(0,0);
    ob.var_y  = kf_y.P(0,0);
    ob.var_r  = kf_r.P(0,0) + kf_r.R(0,0);  // S = P + R
    ob.var_vx = kf_x.P(1,1);
    ob.var_vy = kf_y.P(1,1);

    // 1) logica dinamico robusta: Mahalanobis e consistent motion in parallelo
    double vx = ob.velocity.x, vy = ob.velocity.y;
    double v2 = vx*vx + vy*vy;

    bool robot_rotating = (robot_omega_ > p_omega_threshold_);

    // Check 1: velocità statisticamente significativa (Mahalanobis)
    double mv2 = (vx*vx)/(ob.var_vx + 1e-9) + (vy*vy)/(ob.var_vy + 1e-9);
    bool vel_significativa = (mv2 > p_maha_threshold_) && (v2 > v_min*v_min) && (v2 < v_max*v_max);

    // Check 2: moto coerente (non vibrazione) — net_disp >= 0.1m su almeno 5 campioni
    bool consistent_motion = tracked_obstacle.hasConsistentMotion();

    // Entrambi devono essere veri per classificare come dinamico
    bool appears_dynamic = vel_significativa && consistent_motion;

    // Durante la rotazione del robot le stime di velocità sono inaffidabili:
    // congela completamente la classificazione (no promoting, no demoting).
    if (!robot_rotating) {
      tracked_obstacle.updateDynamicCounter(appears_dynamic);
    }

    if (!tracked_obstacle.isConfirmedDynamic() && tracked_obstacle.getAge() >= 3) {
      ob.velocity.x = 0.0;
      ob.velocity.y = 0.0;

      // trasferisci incertezza velocità -> posizione (jitter envelope)
      // double Tj = 0.3; // 0.2-0.5 tipico
      // ob.var_x += Tj*Tj * ob.var_vx;
      // ob.var_y += Tj*Tj * ob.var_vy;

      // opzionale: se vuoi anche raggio più conservativo quando l'associazione è instabile
      // ob.var_r += Tj*Tj * kf_r.P(1,1);
    }

  // }  <-- RIMOSSO BRACE EXTRA
    
    // FILTRO CERCHI INCERTI SU SEGMENTI AFFIDABILI
    // Se un cerchio è incerto (fading o raggio instabile) E si sovrappone a un segmento, lo scartiamo.
    bool discard = false;
    bool is_uncertain = tracked_obstacle.isFading() || (ob.var_r > 0.05);

    if (is_uncertain) {
      for (const auto& seg : obstacles_.segments) {
        // Usa una distanza conservativa (distanza dal centro al segmento)
        // Nota: obstacles_.segments contiene segmenti già filtrati (count >= 3)
        // SegmentObstacle non ha metodi geometrici, usiamo la matematica base o ricostruiamo Segment
        
        // Ricostruiamo un oggetto Segment temporaneo per usare distanceTo
        Point p1(seg.first_point.x, seg.first_point.y);
        Point p2(seg.last_point.x, seg.last_point.y);
        Segment s_temp(p1, p2);
        
        Point c_center(ob.center.x, ob.center.y);
        if (s_temp.distanceTo(c_center) < ob.radius) {
          discard = true;
          // ROS_INFO("[ObstacleTracker] Discarding uncertain circle ID=%d (var_r=%.3f, fading=%d) on segment.", 
          //          tracked_obstacle.getId(), ob.var_r, tracked_obstacle.isFading());
          break;
        }
      }
    }

    if (!discard) {
      obstacles_.circles.push_back(ob);
    }

  }

  *obstacles_msg = obstacles_;
  obstacles_msg->header.stamp = ros::Time::now();
  obstacles_pub_.publish(obstacles_msg);
}


// Ugly initialization of static members of tracked obstacles...
int    TrackedObstacle::s_next_id_               = 0;
int    TrackedObstacle::s_fade_counter_size_     = 0;
double TrackedObstacle::s_sampling_time_         = 100.0;
double TrackedObstacle::s_process_variance_      = 0.0;
double TrackedObstacle::s_process_variance_dynamic_ = 0.0;
double TrackedObstacle::s_process_rate_variance_ = 0.0;
double TrackedObstacle::s_measurement_variance_  = 0.0;
double TrackedObstacle::s_fade_variance_rate_    = 0.002;
double TrackedObstacle::s_avg_Rx_                = 0.0;
double TrackedObstacle::s_avg_Ry_                = 0.0;
double TrackedObstacle::s_avg_Rr_                = 0.0;
bool   TrackedObstacle::s_avg_R_initialized_     = false;
