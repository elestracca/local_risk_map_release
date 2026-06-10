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

#include <armadillo>

#include "obstacle_detector/utilities/point.h"
#include "obstacle_detector/utilities/segment.h"
#include "obstacle_detector/utilities/circle.h"

namespace obstacle_detector
{

inline double estimateOuterCircleVariance(const Point& center,
                                          const double radius,
                                          const std::list<Point>& point_set) {
  const double min_var = 1e-4;
  const double dN = static_cast<double>(point_set.size());
  if (dN < 1.0) return min_var;

  double sum_sq_outer_err = 0.0;
  for (const Point& point : point_set) {
    const double dist = (point - center).length();
    const double outer_err = std::max(0.0, dist - radius);
    sum_sq_outer_err += outer_err * outer_err;
  }

  const double sigma_sq = sum_sq_outer_err / std::max(1.0, dN - 3.0);
  return std::max(min_var, sigma_sq / dN);
}

/*
 * Returns a total best fit approximation of
 * segment based on given point set. The equation
 * used for fitting is given by
 *    Ax + By = -C
 * and the A, B, C parameters are normalized.
 */
/*
 * Returns a total best fit approximation of
 * segment based on given point set using PCA (Total Least Squares).
 */
Segment fitSegment(const PointSet& point_set) {
  static int num_calls = 0;
  num_calls++;

  int N = point_set.num_points;
  assert(N >= 2);

  // 1. Calculate Centroid
  double mean_x = 0.0;
  double mean_y = 0.0;
  
  PointIterator point = point_set.begin;
  for (int i = 0; i < N; ++i) {
    mean_x += point->x;
    mean_y += point->y;
    std::advance(point, 1);
  }
  mean_x /= N;
  mean_y /= N;

  // 2. Construct Covariance Matrix
  // Cov(X,Y) = E[(X-Mx)(Y-My)]
  double s_xx = 0.0;
  double s_xy = 0.0;
  double s_yy = 0.0;

  point = point_set.begin;
  for (int i = 0; i < N; ++i) {
    double dx = point->x - mean_x;
    double dy = point->y - mean_y;
    s_xx += dx * dx;
    s_xy += dx * dy;
    s_yy += dy * dy;
    std::advance(point, 1);
  }
  // No need to divide by N for direction calculation, but usually Cov is /N
  // s_xx /= N; s_xy /= N; s_yy /= N;

  // 3. Eigendecomposition of 2x2 symmetric matrix
  // [ s_xx  s_xy ]
  // [ s_xy  s_yy ]
  
  // We want the direction of largest variance (dominant eigenvector) for the line direction
  // Or smallest variance for the normal.
  // Eigenvalues lambda of [a b; b d]:
  // det(A-lI) = (a-l)(d-l) - b^2 = l^2 - (a+d)l + ad - b^2 = 0
  // D = (a-d)^2 + 4b^2
  // l1,2 = ((a+d) +/- sqrt(D)) / 2
  
  // We compute the direction vector (VX, VY) corresponding to the LARGEST eigenvalue (Line Direction)
  double D = (s_xx - s_yy) * (s_xx - s_yy) + 4.0 * s_xy * s_xy;
  double eig_max = ((s_xx + s_yy) + std::sqrt(D)) / 2.0;

  double vx, vy;
  // If matrix is diagonal (s_xy ~ 0)
  if (std::abs(s_xy) < 1e-9) {
    if (s_xx >= s_yy) { vx = 1.0; vy = 0.0; } // X-axis dominant
    else              { vx = 0.0; vy = 1.0; } // Y-axis dominant
  } else {
    // (s_xx - lambda) * vx + s_xy * vy = 0
    // => vy = -(s_xx - lambda)/s_xy * vx
    double num = s_xx - eig_max;
    double den = -s_xy; // move s_xy*vy to rhs -> -s_xy*vy
    // better: vy/vx = (lambda - s_xx) / s_xy
    
    // Using simple eigenvector calculation
    vx = s_xy;
    vy = eig_max - s_xx;
    
    // Normalize
    double norm = std::hypot(vx, vy);
    if (norm > 1e-9) {
        vx /= norm;
        vy /= norm;
    } else {
        vx = 1.0; vy = 0.0; // fallback
    }
  }

  // 4. Project endpoints onto the line passing through (mean_x, mean_y) with direction (vx, vy)
  // P_proj = C + dot(P - C, V) * V
  Point p1 = *point_set.begin;
  Point p2 = *point_set.end;
  
  double t1 = (p1.x - mean_x) * vx + (p1.y - mean_y) * vy;
  double t2 = (p2.x - mean_x) * vx + (p2.y - mean_y) * vy;
  
  Point projected_p1, projected_p2;
  projected_p1.x = mean_x + t1 * vx;
  projected_p1.y = mean_y + t1 * vy;
  
  projected_p2.x = mean_x + t2 * vx;
  projected_p2.y = mean_y + t2 * vy;
  
  Segment segment(projected_p1, projected_p2);
  segment.point_sets.push_back(point_set);
  
  return segment;
}

Segment fitSegment(const std::vector<PointSet>& point_sets) {
  static int num_calls = 0;
  num_calls++;

  int N = 0;
  for (const PointSet& ps : point_sets)
    N += ps.num_points;

  assert(N >= 2);

  // 1. Calculate Centroid
  double mean_x = 0.0;
  double mean_y = 0.0;
  
  for (const PointSet& ps : point_sets) {
      PointIterator point = ps.begin;
      for (int i = 0; i < ps.num_points; ++i) {
        mean_x += point->x;
        mean_y += point->y;
        std::advance(point, 1);
      }
  }
  mean_x /= N;
  mean_y /= N;

  // 2. Construct Covariance Matrix
  double s_xx = 0.0;
  double s_xy = 0.0;
  double s_yy = 0.0;

  for (const PointSet& ps : point_sets) {
      PointIterator point = ps.begin;
      for (int i = 0; i < ps.num_points; ++i) {
        double dx = point->x - mean_x;
        double dy = point->y - mean_y;
        s_xx += dx * dx;
        s_xy += dx * dy;
        s_yy += dy * dy;
        std::advance(point, 1);
      }
  }

  // 3. Eigendecomposition (Direction of largest variance)
  double D = (s_xx - s_yy) * (s_xx - s_yy) + 4.0 * s_xy * s_xy;
  double eig_max = ((s_xx + s_yy) + std::sqrt(D)) / 2.0;

  double vx, vy;
  if (std::abs(s_xy) < 1e-9) {
    if (s_xx >= s_yy) { vx = 1.0; vy = 0.0; }
    else              { vx = 0.0; vy = 1.0; }
  } else {
    vx = s_xy;
    vy = eig_max - s_xx;
    double norm = std::hypot(vx, vy);
    if (norm > 1e-9) {
        vx /= norm;
        vy /= norm;
    } else {
        vx = 1.0; vy = 0.0;
    }
  }

  // 4. Project endpoints
  Point p1 = *point_sets.front().begin;
  Point p2 = *point_sets.back().end;
  
  double t1 = (p1.x - mean_x) * vx + (p1.y - mean_y) * vy;
  double t2 = (p2.x - mean_x) * vx + (p2.y - mean_y) * vy;
  
  Point projected_p1, projected_p2;
  projected_p1.x = mean_x + t1 * vx;
  projected_p1.y = mean_y + t1 * vy;
  
  projected_p2.x = mean_x + t2 * vx;
  projected_p2.y = mean_y + t2 * vy;

  Segment segment(projected_p1, projected_p2);
  segment.point_sets = point_sets;

  return segment;
}

/*
 * Returns a total best fit approximation of
 * a circle based on given point set. The equation
 * used for fitting is given by
 *   a1 * x + a2 * y + a3 = -(x^2 + y^2)
 * where parameters a1, a2, a3 are obtained from
 * circle equation
 *   (x-x0)^2 + (y-y0)^2 = r^2.
 */
Circle fitCircle(const std::list<Point>& point_set)
{
  int N = point_set.size();
  assert(N >= 3);

  arma::mat input  = arma::mat(N, 3).zeros();   // [x_i, y_i, 1]
  arma::vec output = arma::vec(N).zeros();      // [-(x_i^2 + y_i^2)]
  arma::vec params = arma::vec(3).zeros();      // [a_1 ; a_2 ; a_3]

  int i = 0;
  for (const Point& point : point_set) {
    input(i, 0) = point.x;
    input(i, 1) = point.y;
    input(i, 2) = 1.0;

    output(i) = -(pow(point.x, 2) + pow(point.y, 2));
    i++;
  }

  // Find a_1, a_2 and a_3 coefficients from linear regression
  params = arma::pinv(input) * output;

  Point center(-params(0) / 2.0, -params(1) / 2.0);
  double radius =  sqrt((params(0) * params(0) + params(1) * params(1)) / 4.0 - params(2));

  const double var_est = estimateOuterCircleVariance(center, radius, point_set);

  Circle c(center, radius);
  c.var_x = var_est;
  c.var_y = var_est;
  c.var_r = var_est;

  return c;
}

} // namespace obstacle_detector
