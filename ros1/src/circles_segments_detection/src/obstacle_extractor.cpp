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

#include "obstacle_detector/obstacle_extractor.h"
#include "obstacle_detector/utilities/figure_fitting.h"
#include "obstacle_detector/utilities/math_utilities.h"

#include <limits>

using namespace std;
using namespace obstacle_detector;

namespace {

double estimateOuterCircleVarianceFromPointSets(const obstacle_detector::Circle& circle) {
  const double min_var = 1e-4;
  double sum_sq_outer_err = 0.0;
  int n_points = 0;

  for (const obstacle_detector::PointSet& ps : circle.point_sets) {
    auto it = ps.begin;
    for (int k = 0; k < ps.num_points; ++k, std::advance(it, 1)) {
      const double dist = (*it - circle.center).length();
      const double outer_err = std::max(0.0, dist - circle.radius);
      sum_sq_outer_err += outer_err * outer_err;
      ++n_points;
    }
  }

  if (n_points < 1) return min_var;

  const double dof = std::max(1.0, static_cast<double>(n_points) - 3.0);
  const double sigma_sq = sum_sq_outer_err / dof;
  return std::max(min_var, sigma_sq / static_cast<double>(n_points));
}

void assignCircleOuterVariance(obstacle_detector::Circle& circle) {
  const double var_est = estimateOuterCircleVarianceFromPointSets(circle);
  circle.var_x = var_est;
  circle.var_y = var_est;
  circle.var_r = var_est;
}

}  // namespace

ObstacleExtractor::ObstacleExtractor(ros::NodeHandle& nh, ros::NodeHandle& nh_local) : nh_(nh), nh_local_(nh_local) {
  p_active_ = false;

  params_srv_ = nh_local_.advertiseService("params", &ObstacleExtractor::updateParams, this);
  initialize();
}

ObstacleExtractor::~ObstacleExtractor() {
  nh_local_.deleteParam("active");
  nh_local_.deleteParam("use_scan");
  nh_local_.deleteParam("use_pcl");

  nh_local_.deleteParam("circles_from_visibles");
  nh_local_.deleteParam("discard_converted_segments");
  nh_local_.deleteParam("transform_coordinates");

  nh_local_.deleteParam("min_group_points");
  nh_local_.deleteParam("max_group_distance");
  nh_local_.deleteParam("distance_proportion");
  nh_local_.deleteParam("max_split_distance");
  nh_local_.deleteParam("max_merge_separation");
  nh_local_.deleteParam("max_merge_spread");
  nh_local_.deleteParam("max_circle_radius");
  nh_local_.deleteParam("radius_enlargement");
  nh_local_.deleteParam("max_circle_gap");
  nh_local_.deleteParam("max_circle_fit_rmse");

  nh_local_.deleteParam("frame_id");
  nh_local_.deleteParam("static_map_topic");
  nh_local_.deleteParam("static_occupied_thresh");
}

bool ObstacleExtractor::updateParams(std_srvs::Empty::Request &req, std_srvs::Empty::Response &res) {
  bool prev_active = p_active_;

  // --- Node activation and input source ---
  nh_local_.param<bool>("active", p_active_, true);                // Enable/disable the node
  nh_local_.param<bool>("use_scan", p_use_scan_, true);            // Subscribe to LaserScan topic
  nh_local_.param<bool>("use_pcl", p_use_pcl_, false);             // Subscribe to PointCloud topic (alternative to scan)

  // --- Detection behavior flags ---
  // Only convert segments to circles if the segment is fully visible (not occluded)
  nh_local_.param<bool>("circles_from_visibles", p_circles_from_visibles_, false);
  // Remove segments that have been converted to circles (avoid duplicates)
  nh_local_.param<bool>("discard_converted_segments", p_discard_converted_segments_, true);
  // Transform detected obstacles from base_frame to p_frame_id_ (e.g. odom)
  nh_local_.param<bool>("transform_coordinates", p_transform_coordinates_, true);

  // --- Point grouping (groupPoints) ---
  // Minimum number of points to form a valid group/segment
  nh_local_.param<int>("min_group_points", p_min_group_points_, 5);
  // Max absolute distance [m] between consecutive points to stay in the same group
  nh_local_.param<double>("max_group_distance", p_max_group_distance_, 0.15);
  // Range-proportional distance factor: effective gap threshold = max_group_distance + range * distance_proportion
  nh_local_.param<double>("distance_proportion", p_distance_proportion_, 0.005);

  // --- Segment splitting (detectSegments) ---
  // Max perpendicular distance [m] from a point to the segment chord before splitting
  // (range-adaptive: actual threshold = max_split_distance + range * distance_proportion)
  nh_local_.param<double>("max_split_distance", p_max_split_distance_, 0.05);

  // --- Segment merging (mergeSegments) ---
  // Max distance [m] between endpoints of two segments to consider merging them
  nh_local_.param<double>("max_merge_separation", p_max_merge_separation_, 0.3);
  // Max perpendicular distance [m] from one segment's endpoints to the other's line (collinearity check)
  nh_local_.param<double>("max_merge_spread", p_max_merge_spread_, 0.3);

  // --- Circle detection and merging ---
  // Max allowed radius [m] for a detected circle (larger ones are rejected)
  nh_local_.param<double>("max_circle_radius", p_max_circle_radius_, 0.6);
  // Safety margin [m] added to circle radius when publishing (for path planning)
  nh_local_.param<double>("radius_enlargement", p_radius_enlargement_, 0.0);
  // Max gap [m] between circle boundaries to allow merging two circles into one
  nh_local_.param<double>("max_circle_gap", p_max_circle_gap_, 0.5);
  // Max RMSE [m] for direct circle fitting (bypasses segment splitting)
  nh_local_.param<double>("max_circle_fit_rmse", p_max_circle_fit_rmse_, 0.03);

  // --- Output frame and static map filtering ---
  // Target frame for transformed obstacles
  nh_local_.param<string>("frame_id", p_frame_id_, "darko/odom");
  // Topic of the static occupancy grid used to filter out known walls
  nh_local_.param<std::string>("static_map_topic", p_static_map_topic_, "/darko/move_base/global_costmap/costmap");
  // Occupancy value threshold [0-100] above which a cell is considered a known static obstacle
  nh_local_.param<int>("static_occupied_thresh", p_static_occupied_thresh_, 30);
  if (p_active_ != prev_active) {
    if (p_active_) {
      if (p_use_scan_)
        scan_sub_ = nh_.subscribe("merged_laser/scan", 10, &ObstacleExtractor::scanCallback, this);
      else if (p_use_pcl_)
        pcl_sub_ = nh_.subscribe("pcl", 10, &ObstacleExtractor::pclCallback, this);
      static_map_sub_ = nh_.subscribe(p_static_map_topic_, 1, &ObstacleExtractor::staticMapCallback, this);

      obstacles_pub_ = nh_.advertise<obstacle_detector::Obstacles>("raw_obstacles", 10);
    }
    else {
      // Send empty message
      obstacle_detector::ObstaclesPtr obstacles_msg(new obstacle_detector::Obstacles);
      obstacles_msg->header.frame_id = p_frame_id_;
      obstacles_msg->header.stamp = ros::Time::now();
      obstacles_pub_.publish(obstacles_msg);

      scan_sub_.shutdown();
      pcl_sub_.shutdown();
      static_map_sub_.shutdown();
      obstacles_pub_.shutdown();
    }
  }

  return true;
}

void ObstacleExtractor::scanCallback(const sensor_msgs::LaserScan::ConstPtr scan_msg) {
  base_frame_id_ = scan_msg->header.frame_id;
  stamp_ = scan_msg->header.stamp;

  double phi = scan_msg->angle_min;

  for (const float r : scan_msg->ranges) {
    if (r >= scan_msg->range_min && r <= scan_msg->range_max)
      input_points_.push_back(Point::fromPoolarCoords(r, phi));

    phi += scan_msg->angle_increment;
  }

  processPoints();
}

void ObstacleExtractor::pclCallback(const sensor_msgs::PointCloud::ConstPtr pcl_msg) {
  base_frame_id_ = pcl_msg->header.frame_id;
  stamp_ = pcl_msg->header.stamp;

  for (const geometry_msgs::Point32& point : pcl_msg->points)
    input_points_.push_back(Point(point.x, point.y));

  processPoints();
}

void ObstacleExtractor::staticMapCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
  std::lock_guard<std::mutex> lk(map_mtx_);
  static_map_ = *msg;
  has_static_map_ = true;
}

bool ObstacleExtractor::worldToMap(const nav_msgs::OccupancyGrid& map,
                                  double wx, double wy,
                                  int& mx, int& my) const {
  const double origin_x = map.info.origin.position.x;
  const double origin_y = map.info.origin.position.y;
  const double res = map.info.resolution;

  if (wx < origin_x || wy < origin_y) return false;

  mx = (int)std::floor((wx - origin_x) / res);
  my = (int)std::floor((wy - origin_y) / res);

  if (mx < 0 || my < 0) return false;
  if (mx >= (int)map.info.width || my >= (int)map.info.height) return false;

  return true;
}

bool ObstacleExtractor::isStaticOccupiedAt(double x_map, double y_map) const {
  std::lock_guard<std::mutex> lk(map_mtx_);
  if (!has_static_map_) return false;

  int mx, my;
  if (!worldToMap(static_map_, x_map, y_map, mx, my)) return false;

  const int idx = my * static_map_.info.width + mx;
  if (idx < 0 || idx >= (int)static_map_.data.size()) return false;

  const int8_t v = static_map_.data[idx];
  // -1 = unknown, 0 = free, 100 = occupied (tipico). Soglia configurabile.
  if (v < 0) return false; // unknown -> non bloccare
  return (v >= p_static_occupied_thresh_);
}


void ObstacleExtractor::processPoints() {
  segments_.clear();
  circles_.clear();

  // Cache TF from sensor/base frame to static map frame for point-wise occupancy checks.
  have_base_to_static_map_cached_ = false;
  std::string static_map_frame_id;
  {
    std::lock_guard<std::mutex> lk(map_mtx_);
    if (has_static_map_)
      static_map_frame_id = static_map_.header.frame_id;
  }

  if (!static_map_frame_id.empty()) {
    try {
      tf_listener_.waitForTransform(static_map_frame_id, base_frame_id_, stamp_, ros::Duration(0.1));
      tf_listener_.lookupTransform(static_map_frame_id, base_frame_id_, stamp_, base_to_static_map_cached_);
      have_base_to_static_map_cached_ = true;
    }
    catch (tf::TransformException&) {
      have_base_to_static_map_cached_ = false;
    }
  }

  groupPoints();  // Grouping points simultaneously detects segments
  mergeSegments();

  detectCircles();
  // detectCirclesFromSegmentGroups();
  // absorbSegmentsIntoCircles();

  mergeCircles();

  publishObstacles();

  input_points_.clear();
}

void ObstacleExtractor::groupPoints() {
  static double sin_dp = std::sin(2.0 * p_distance_proportion_);

  PointSet point_set;
  point_set.begin = input_points_.begin();
  point_set.end = input_points_.begin();
  point_set.num_points = 1;
  point_set.is_visible = true;

  if (input_points_.empty())
    return;

  // FIX: niente UB. Parto dal secondo punto.
  for (auto point = std::next(input_points_.begin()); point != input_points_.end(); ++point) {
    double range = (*point).length();
    double distance = (*point - *point_set.end).length();

    // Se stanno abbastanza vicini, continua il gruppo
    if (distance < p_max_group_distance_ + range * p_distance_proportion_) {
      point_set.end = point;
      point_set.num_points++;
      continue;
    }

    // Altrimenti chiudiamo il gruppo corrente e ne apriamo uno nuovo
    double prev_range = (*point_set.end).length();

    // Protezione numerica
    double sin_d = 0.0;
    bool sin_d_valid = (range > 1e-9 && prev_range > 1e-9);

    if (sin_d_valid) {
      // Heron's equation
      double p = (range + prev_range + distance) / 2.0;
      double under = p * (p - range) * (p - prev_range) * (p - distance);
      double S = std::sqrt(std::max(0.0, under));
      sin_d = 2.0 * S / (range * prev_range);
    } else {
      // se i range sono strani, forziamo un "corner-ish" e non usiamo sin_d
      sin_d = 1.0;
    }

    // (OPZIONALE MA CONSIGLIATO) break esplicito ai corner:
    // se l'angolo tra raggi è molto grande, conviene spezzare sempre.
    // Regola su sin: sin(20°) ~ 0.342
    // const double break_sin = std::sin(20.0 * M_PI / 180.0);
    // if (std::abs(sin_d) > break_sin) {
    //   detectSegments(point_set);

    //   point_set.begin = point;
    //   point_set.end = point;
    //   point_set.num_points = 1;
    //   point_set.is_visible = true;
    //   continue;
    // }

    if (std::abs(sin_d) < sin_dp && range < prev_range)
      point_set.is_visible = false;

    detectSegments(point_set);

    // Begin new point set
    point_set.begin = point;
    point_set.end = point;
    point_set.num_points = 1;
    point_set.is_visible = (std::abs(sin_d) > sin_dp || range < prev_range);
  }

  detectSegments(point_set); // Check the last point set too!
}



void ObstacleExtractor::detectSegments(const PointSet& point_set) {
  if (point_set.num_points < p_min_group_points_)
    return;

  Segment segment(*point_set.begin, *point_set.end);  // Use Iterative End Point Fit

  // FIX: Use Chord (p1-p2) for splitting check, NOT regression line.
  // This ensures corners are detected (max deviation from chord).
  // if (p_use_split_and_merge_)
  //   segment = fitSegment(point_set);

  // Scarta segmento corrotto
  if (std::isnan(segment.first_point.x) || std::isnan(segment.first_point.y) ||
      std::isnan(segment.last_point.x)  || std::isnan(segment.last_point.y)  ||
      std::isinf(segment.first_point.x) || std::isinf(segment.first_point.y) ||
      std::isinf(segment.last_point.x)  || std::isinf(segment.last_point.y)) {
    return;
  }

  PointIterator set_divider = point_set.end;
  double max_distance = 0.0;

  int split_index = 0;
  int point_index = 0;

  auto after_end = std::next(point_set.end);

  for (auto point = point_set.begin; point != after_end; ++point) {
    ++point_index;

    double distance = segment.distanceTo(*point);

    if (distance >= max_distance) {
      double r = (*point).length();

      if (distance > p_max_split_distance_ + r * p_distance_proportion_) {
        max_distance = distance;
        set_divider = point;
        split_index = point_index;
      }
    }
  }

  // Split the set only if the sub-groups are not 'small'
  if (max_distance > 0.0 &&
      split_index > p_min_group_points_ &&
      split_index < point_set.num_points - p_min_group_points_) {

    // Before splitting, try fitting a circumscribed circle to the whole group.
    // Static map check uses the visible surface (midpoint of first/last points),
    // NOT the circle center (which is behind the surface for convex obstacles).
    if (point_set.num_points >= 3) {
      // Check visible surface against static map
      Point surface_mid;
      surface_mid.x = (point_set.begin->x + point_set.end->x) / 2.0;
      surface_mid.y = (point_set.begin->y + point_set.end->y) / 2.0;

      bool on_static = false;
      if (have_base_to_static_map_cached_) {
        Point s_map = transformPoint(surface_mid, base_to_static_map_cached_);
        on_static = isStaticOccupiedAt(s_map.x, s_map.y);
      }

      
    }

    PointSet subset1, subset2;

    subset1.begin = point_set.begin;
    subset1.end = set_divider;
    subset1.num_points = split_index;
    subset1.is_visible = point_set.is_visible;

    subset2.begin = set_divider;
    subset2.end = point_set.end;
    subset2.num_points = point_set.num_points - split_index + 1;
    subset2.is_visible = point_set.is_visible;

    detectSegments(subset1);
    detectSegments(subset2);
    return;
  }

  // Add the segment - Perform final fit using PCA if no split occurs
  segment = fitSegment(point_set);

  segments_.push_back(segment);
}


void ObstacleExtractor::mergeSegments() {
  // Usiamo un while per controllare manualmente l'incremento di 'i'
  auto i = segments_.begin();
  
  while (i != segments_.end()) {
    bool merged = false;
    
    // Partiamo dal segmento successivo a 'i'
    auto j = i;
    ++j; // j = i + 1

    while (j != segments_.end()) {
      Segment merged_segment;

      // Nota: compareSegments controlla già if (&s1 == &s2), ma col loop j=i+1 è superfluo
      if (compareSegments(*i, *j, merged_segment)) {
        
        // 1. Aggiorniamo 'i' con il risultato del merge (senza invalidare iteratori)
        *i = merged_segment;

        // 2. Cancelliamo 'j'. Erase restituisce il PROSSIMO iteratore valido.
        j = segments_.erase(j);
        
        // Segnaliamo che abbiamo fatto un merge
        merged = true;
        
        // Poiché 'i' è cambiato (è diventato più grande), potrebbe ora 
        // unirsi con altri segmenti che abbiamo già controllato o successivi.
        // Interrompiamo il giro interno per ricominciare a controllare 'i' contro tutti.
        break; 
      } else {
        ++j;
      }
    }

    if (merged) {
      // Se abbiamo unito qualcosa in 'i', NON incrementiamo 'i'.
      // Dobbiamo rimanere su questo elemento per vedere se si può unire ancora 
      // con i nuovi vicini nel prossimo ciclo.
    } else {
      // Se non abbiamo unito nulla, passiamo al prossimo segmento
      ++i;
    }
  }
}

bool ObstacleExtractor::compareSegments(const Segment& s1,
                                        const Segment& s2,
                                        Segment& merged_segment)
{
  if (&s1 == &s2)
    return false;

  // --------------------------------------------------
  // 1) Angolo tra direzioni (dot product, robusto)
  // --------------------------------------------------
  double dx1 = s1.last_point.x - s1.first_point.x;
  double dy1 = s1.last_point.y - s1.first_point.y;
  double dx2 = s2.last_point.x - s2.first_point.x;
  double dy2 = s2.last_point.y - s2.first_point.y;

  double n1 = std::sqrt(dx1*dx1 + dy1*dy1);
  double n2 = std::sqrt(dx2*dx2 + dy2*dy2);

  if (n1 < 1e-9 || n2 < 1e-9)
    return false;

  dx1 /= n1;  dy1 /= n1;
  dx2 /= n2;  dy2 /= n2;

  // abs(dot) → indipendente dall’orientamento
  double dot = std::fabs(dx1*dx2 + dy1*dy2);
  dot = clamp(dot, 0.0, 1.0);

  double theta = std::acos(dot);

  const double max_merge_angle = 15.0 * M_PI / 180.0;
  if (theta > max_merge_angle)
    return false;

  // --------------------------------------------------
  // 2) Prossimità
  // --------------------------------------------------
  if (!checkSegmentsProximity(s1, s2))
    return false;

  // --------------------------------------------------
  // 3) COLLINEARITÀ TRA I SEGMENTI ORIGINALI (chiave!)
  // --------------------------------------------------
  // Questo blocca definitivamente i corner a 90°
  const double strict_spread = 0.03;  // puoi ridurlo a 0.05 se serve
  if (!mutualCollinearity(s1, s2, strict_spread))
    return false;

  // --------------------------------------------------
  // 4) Ora ha senso rifittare
  // --------------------------------------------------
  std::vector<PointSet> point_sets;
  point_sets.insert(point_sets.end(), s1.point_sets.begin(), s1.point_sets.end());
  point_sets.insert(point_sets.end(), s2.point_sets.begin(), s2.point_sets.end());

  Segment segment = fitSegment(point_sets);

  // Check finale (opzionale ma sicuro)
  if (!checkSegmentsCollinearity(segment, s1, s2))
    return false;

  merged_segment = segment;
  return true;
}


bool ObstacleExtractor::checkSegmentsProximity(const Segment& s1, const Segment& s2) {
  return (s1.trueDistanceTo(s2.first_point) < p_max_merge_separation_ ||
          s1.trueDistanceTo(s2.last_point)  < p_max_merge_separation_ ||
          s2.trueDistanceTo(s1.first_point) < p_max_merge_separation_ ||
          s2.trueDistanceTo(s1.last_point)  < p_max_merge_separation_);
}

bool ObstacleExtractor::checkSegmentsCollinearity(const Segment& segment, const Segment& s1, const Segment& s2) {
  return (segment.distanceTo(s1.first_point) < p_max_merge_spread_ &&
          segment.distanceTo(s1.last_point)  < p_max_merge_spread_ &&
          segment.distanceTo(s2.first_point) < p_max_merge_spread_ &&
          segment.distanceTo(s2.last_point)  < p_max_merge_spread_);
}

void ObstacleExtractor::detectCircles() {
  for (auto segment = segments_.begin(); segment != segments_.end(); ++segment) {
    if (p_circles_from_visibles_) {
      bool segment_is_visible = true;
      for (const PointSet& ps : segment->point_sets) {
        if (!ps.is_visible) {
          segment_is_visible = false;
          break;
        }
      }
      if (!segment_is_visible)
        continue;
    }

    Circle circle(*segment);
    // circle.radius += p_radius_enlargement_;

    if (circle.radius < p_max_circle_radius_) {
      assignCircleOuterVariance(circle);

      Point surface_mid;
      surface_mid.x = (segment->first_point.x + segment->last_point.x) / 2.0;
      surface_mid.y = (segment->first_point.y + segment->last_point.y) / 2.0;

      Point s_map = surface_mid;
      if (have_base_to_static_map_cached_)
        s_map = transformPoint(surface_mid, base_to_static_map_cached_);


      if (isStaticOccupiedAt(s_map.x, s_map.y)) {
        continue;  // superficie su cella occupata => ostacolo noto offline
      }
        

      circles_.push_back(circle);

      if (p_discard_converted_segments_) {
        segment = segments_.erase(segment);
        --segment;
      }
    }
  }
}

void ObstacleExtractor::mergeCircles() {
  auto i = circles_.begin();
  
  while (i != circles_.end()) {
    bool merged = false;
    auto j = std::next(i); // j = i + 1

    while (j != circles_.end()) {
      Circle merged_circle;

      if (compareCircles(*i, *j, merged_circle)) {
        // 1. Sovrascriviamo 'i' con il cerchio unito
        *i = merged_circle;

        // 2. Cancelliamo 'j' in modo sicuro
        j = circles_.erase(j);
        
        // 3. Flagghiamo e rompiamo il ciclo interno per ricontrollare 'i'
        merged = true;
        break;
      } else {
        ++j;
      }
    }

    if (!merged) {
      ++i;
    }
  }
}

bool ObstacleExtractor::compareCircles(const Circle& c1, const Circle& c2, Circle& merged_circle) {
  if (&c1 == &c2)
    return false;

  double d_centers = (c2.center - c1.center).length();

  // Caso 1: c1 è dentro c2
  if (d_centers + c1.radius <= c2.radius) {
    merged_circle = c2;
    return true;
  }

  // Caso 2: c2 è dentro c1
  if (d_centers + c2.radius <= c1.radius) {
    merged_circle = c1;
    return true;
  }

  // Calcolo del gap
  double boundary_gap = d_centers - (c1.radius + c2.radius);

  // Caso 3: Intersezione o vicinanza (Merge)
  if (boundary_gap <= p_max_circle_gap_) {
    
    // Calcolo corretto del raggio che racchiude entrambi
    // Il diametro del nuovo cerchio è la distanza tra i due estremi più lontani
    double span = d_centers + c1.radius + c2.radius;
    double new_radius = span / 2.0;

    // Se il nuovo raggio è troppo grande, abortiamo il merge
    if (new_radius >= p_max_circle_radius_)
        return false;

    // Calcolo del nuovo centro
    // Il centro si sposta lungo la linea che collega c1 e c2
    // Vettore unitario da c1 a c2
    double dx = c2.center.x - c1.center.x;
    double dy = c2.center.y - c1.center.y;
    
    // Evitiamo divisioni per zero se i centri sono identici
    if (d_centers < 0.0001) {
        merged_circle = (c1.radius > c2.radius) ? c1 : c2;
        merged_circle.radius = std::max(c1.radius, c2.radius); // O una logica di espansione
      return true;
    }

    double u_x = dx / d_centers;
    double u_y = dy / d_centers;

    // Distanza del nuovo centro dal centro di c1
    // Formula: new_center = c1_center + unit_vec * (new_radius - c1_radius)
    double dist_new_center_from_c1 = new_radius - c1.radius;

    Point new_center;
    new_center.x = c1.center.x + u_x * dist_new_center_from_c1;
    new_center.y = c1.center.y + u_y * dist_new_center_from_c1;

    merged_circle = Circle(new_center, new_radius);

    // Uniamo i point sets per mantenere traccia dei punti originali
    merged_circle.point_sets.insert(merged_circle.point_sets.end(), c1.point_sets.begin(), c1.point_sets.end());
    merged_circle.point_sets.insert(merged_circle.point_sets.end(), c2.point_sets.begin(), c2.point_sets.end());

    assignCircleOuterVariance(merged_circle);

    return true;
  }

  return false;
}


void ObstacleExtractor::absorbSegmentsIntoCircles() {
  if (circles_.empty() || segments_.empty())
    return;

  const double margin = 0.15;

  auto seg = segments_.begin();
  while (seg != segments_.end()) {
    if (seg->length() > 0.5) {
      seg++;
      continue;
    }

    double mx = 0.5 * (seg->first_point.x + seg->last_point.x);
    double my = 0.5 * (seg->first_point.y + seg->last_point.y);

    bool absorbed = false;
    for (auto& circle : circles_) {
      double dx = mx - circle.center.x;
      double dy = my - circle.center.y;
      double dist_mid = std::sqrt(dx*dx + dy*dy);

      if (dist_mid > circle.radius + margin)
        continue;

      // Check that segment endpoints approximately lie on the circle contour
      double d1x = seg->first_point.x - circle.center.x;
      double d1y = seg->first_point.y - circle.center.y;
      double radial_err1 = std::fabs(std::sqrt(d1x*d1x + d1y*d1y) - circle.radius);

      double d2x = seg->last_point.x - circle.center.x;
      double d2y = seg->last_point.y - circle.center.y;
      double radial_err2 = std::fabs(std::sqrt(d2x*d2x + d2y*d2y) - circle.radius);

      if (radial_err1 > margin || radial_err2 > margin)
        continue;

      // Absorb: collect all points from circle + segment, refit
      std::list<Point> all_points;
      for (const PointSet& ps : circle.point_sets) {
        for (auto it = ps.begin; it != ps.end; ++it)
          all_points.push_back(*it);
      }
      for (const PointSet& ps : seg->point_sets) {
        for (auto it = ps.begin; it != ps.end; ++it)
          all_points.push_back(*it);
      }

      if (all_points.size() < 3)
        continue;

      Circle new_circle = fitCircle(all_points);
      if (new_circle.radius >= p_max_circle_radius_)
        continue;

      // Keep combined point_sets for potential further merges
      new_circle.point_sets = circle.point_sets;
      new_circle.point_sets.insert(new_circle.point_sets.end(),
                                   seg->point_sets.begin(), seg->point_sets.end());
      circle = new_circle;
      seg = segments_.erase(seg);
      absorbed = true;
      break;
    }

    if (!absorbed)
      ++seg;
  }
}

void ObstacleExtractor::publishObstacles() {
  obstacle_detector::ObstaclesPtr obstacles_msg(new obstacle_detector::Obstacles);
  obstacles_msg->header.stamp = stamp_;

  if (p_transform_coordinates_) {
    tf::StampedTransform transform;

    try {
      tf_listener_.waitForTransform(p_frame_id_, base_frame_id_, stamp_, ros::Duration(0.1));
      tf_listener_.lookupTransform(p_frame_id_, base_frame_id_, stamp_, transform);
    }
    catch (tf::TransformException& ex) {
      // ROS_INFO_STREAM(ex.what());
      return;
    }

    for (Segment& s : segments_) {
      s.first_point = transformPoint(s.first_point, transform);
      s.last_point = transformPoint(s.last_point, transform);
    }

    for (Circle& c : circles_)
      c.center = transformPoint(c.center, transform);

    obstacles_msg->header.frame_id = p_frame_id_;
  }
  else
    obstacles_msg->header.frame_id = base_frame_id_;


  for (const Segment& s : segments_) {
    SegmentObstacle segment;

    segment.first_point.x = s.first_point.x;
    segment.first_point.y = s.first_point.y;
    segment.last_point.x = s.last_point.x;
    segment.last_point.y = s.last_point.y;

    obstacles_msg->segments.push_back(segment);
  }

  for (const Circle& c : circles_) {
    // if (c.center.x > p_min_x_limit_ && c.center.x < p_max_x_limit_ &&
    //     c.center.y > p_min_y_limit_ && c.center.y < p_max_y_limit_) {
        CircleObstacle circle;

        circle.center.x = c.center.x;
        circle.center.y = c.center.y;
        circle.velocity.x = 0.0;
        circle.velocity.y = 0.0;
        circle.radius = c.radius;
        circle.true_radius = c.radius - p_radius_enlargement_;
        circle.var_x = c.var_x;
        circle.var_y = c.var_y;
        circle.var_r = c.var_r;

        obstacles_msg->circles.push_back(circle);
    // }
  }

  obstacles_pub_.publish(obstacles_msg);
}
