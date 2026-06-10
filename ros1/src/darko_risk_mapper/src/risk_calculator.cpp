#include "darko_risk_mapper/risk_calculator.h"
#include <iostream>
#include <cmath>
#include <limits>
#include <algorithm>
#include <queue>

namespace DarkoRiskLocalMap
{

RiskCalculator::RiskCalculator() : static_obstacle_dist_(4.0), static_vel_thresh_(0.04) {}

RiskCalculator::~RiskCalculator() {}

double RiskCalculator::Phi(double z)
{
    // CDF of standard normal distribution: 0.5 * erfc(-z / sqrt(2))
    return 0.5 * std::erfc(-z * M_SQRT1_2);
}

double RiskCalculator::pointSegmentDistance(double x0, double y0, double x1, double y1, double x2, double y2)
{
    double dx = x2 - x1;
    double dy = y2 - y1;
    if (std::abs(dx) < 1e-9 && std::abs(dy) < 1e-9) // Point segment
    {
        return std::sqrt(std::pow(x0 - x1, 2) + std::pow(y0 - y1, 2));
    }

    double t = ((x0 - x1) * dx + (y0 - y1) * dy) / (dx * dx + dy * dy);

    if (t < 0)
    {
        dx = x0 - x1;
        dy = y0 - y1;
    }
    else if (t > 1)
    {
        dx = x0 - x2;
        dy = y0 - y2;
    }
    else
    {
        // Closest point on the segment
        double cx = x1 + t * dx;
        double cy = y1 + t * dy;
        dx = x0 - cx;
        dy = y0 - cy;
    }
    return std::sqrt(dx * dx + dy * dy);
}

void RiskCalculator::buildNearOcclusionMask(
    int W, int H,
    const std::vector<uint8_t>& occluded,
    int R,
    int robot_x, int robot_y,
    std::vector<uint8_t>& near_occ) const
{
    near_occ.assign(W * H, 0);

    if ((int)occluded.size() != W * H) return;

    if (R <= 0) {
        near_occ = occluded;
        return;
    }

    const int INF = 1e9;
    std::vector<int> dist(W * H, INF);

    // For each cell, store the occluded seed index that reached it first
    std::vector<int> seed_id(W * H, -1);

    std::deque<int> q;

    // Multi-source init
    for (int i = 0; i < W * H; ++i) {
        if (occluded[i]) {
            dist[i] = 0;
            seed_id[i] = i;
            near_occ[i] = 1;
            q.push_back(i);
        }
    }

    auto isBehindSeedWrtRobot = [&](int seed_i, int n_i) -> bool {
        // Convert indices to grid coordinates
        const int sx = seed_i % W;
        const int sy = seed_i / W;
        const int nx = n_i % W;
        const int ny = n_i / W;

        // Vectors from robot
        const int vxs = sx - robot_x;
        const int vys = sy - robot_y;
        const int vxn = nx - robot_x;
        const int vyn = ny - robot_y;

        // If seed is the robot cell (degenerate), accept (rare)
        const int ds2 = vxs * vxs + vys * vys;
        const int dn2 = vxn * vxn + vyn * vyn;
        if (ds2 == 0) return true;

        // 1) Same half-plane: dot(robot->seed, robot->neighbor) >= 0
        const int dot = vxs * vxn + vys * vyn;
        if (dot < 0) return false;

        // 2) Neighbor not closer than seed (i.e., not "in front")
        // Allow tiny slack of 0 (integer grid), but you can use -1 for tolerance.
        if (dn2 < ds2) return false;

        return true;
    };

    const int dx[4] = {1, -1, 0, 0};
    const int dy[4] = {0, 0, 1, -1};

    while (!q.empty()) {
        const int cur = q.front(); q.pop_front();
        const int d = dist[cur];
        
        // Propagation limit
        if (d >= R) continue;

        const int cx = cur % W;
        const int cy = cur / W;
        const int sid = seed_id[cur];

        for (int k = 0; k < 4; ++k) {
            const int nx = cx + dx[k];
            const int ny = cy + dy[k];
            
            if (nx < 0 || nx >= W || ny < 0 || ny >= H) continue;

            const int ni = nx + ny * W;
            
            // Optimization: if already visited with shorter/equal dist, skip
            if (dist[ni] <= d + 1) continue;

            // Directional check
            if (!isBehindSeedWrtRobot(sid, ni)) continue;

            dist[ni] = d + 1;
            seed_id[ni] = sid;
            near_occ[ni] = 1;
            q.push_back(ni);
        }
    }
}

std::vector<double> RiskCalculator::computeCollisionMap(
    const nav_msgs::MapMetaData& info,
    const obstacle_detector::Obstacles& obstacles,
    double robot_r,
    double sigma_rx, 
    double sigma_ry,
    std::vector<uint8_t>& visible_mask, 
    std::vector<double>& moving_map_out)
{
    const int W = info.width;
    const int H = info.height;
    
    // Safety check
    if (W * H <= 0) return std::vector<double>();

    const double res = info.resolution;
    const double ox  = info.origin.position.x;
    const double oy  = info.origin.position.y;

    const int center_x = W / 2;
    const int center_y = H / 2;

    // robot coordinates (center cell)
    const double rx = ox + (center_x + 0.5) * res;
    const double ry = oy + (center_y + 0.5) * res;

    std::vector<double> collision_map(W * H, 0.0);
    moving_map_out.assign(W * H, 0.0);
    visible_mask.assign(W * H, 1);
    
    // Shadows calculation is done during the loop below
    
    // LAMBDAS from original code for readability
    auto clamp01 = [](double p){
        return (p < 0.0) ? 0.0 : ((p > 1.0) ? 1.0 : p);
    };

    auto pSeg = [&](double d_mean, double sigma_d, double r)->double {
        if (sigma_d < 1e-9) return (d_mean <= r) ? 1.0 : 0.0;
        const double z = (r - d_mean) / sigma_d;
        return clamp01(Phi(z));
    };

    auto pCircFromSigma = [&](double d_mean, double sigma_diff, double R_mean)->double {
        if (sigma_diff < 1e-9) return (d_mean <= R_mean) ? 1.0 : 0.0;
        const double z = (R_mean - d_mean) / sigma_diff;
        return clamp01(Phi(z));
    };

    // Parallelization opportunity here with #pragma omp parallel for
    for (int iy = 0; iy < H; ++iy)
    {
        const double cy = oy + (iy + 0.5) * res;

        for (int ix = 0; ix < W; ++ix)
        {
            const double cx = ox + (ix + 0.5) * res;
            
            // =======================
            // 1) PASS NOMINALE
            // =======================
            double pNoCollisionStatic = 1.0;
            // double pNoCollisionMoving = 1.0; // Implicit in loop

            // SEGMENTS (All static)
            for (const auto &seg : obstacles.segments)
            {
                const double d_mean = pointSegmentDistance(
                    cx, cy,
                    seg.first_point.x, seg.first_point.y,
                    seg.last_point.x,  seg.last_point.y
                );

                const double sigma_d = std::sqrt(sigma_rx*sigma_rx + sigma_ry*sigma_ry + seg.var_d); // Simplified combined sigma
                const double p = pSeg(d_mean, sigma_d, robot_r);

                pNoCollisionStatic *= (1.0 - p);
                if (pNoCollisionStatic < 1e-3) { pNoCollisionStatic = 0.0; break; }
            }

            // CIRCLES (Mixed static/moving)
            bool staticStillPossible = (pNoCollisionStatic > 1e-6);
            
            // Only process circles if we haven't already collided consistently with segments
            if (staticStillPossible) {
                for (const auto &circle : obstacles.circles)
                {
                    const float vx  = circle.velocity.x;
                    const float vy  = circle.velocity.y;
                    const float vel = std::sqrt(vx*vx + vy*vy);

                    // Threshold to decide moving vs static
                    // Using hardcoded 0.2f from original code or user param
                    bool is_moving = (vel > 0.2f); // Could use static_vel_thresh_ member if preferred

                    if (is_moving)
                    {
                        // MOVING
                        double pColl_max = 0.0;
                        const double starting_cov_x = circle.var_x;
                        const double starting_cov_y = circle.var_y;

                        const double ds = 0.4;
                        const double dt = ds / vel;
                        // Avoid infinite loop if vel is tiny (though covered by is_moving check)
                        if (dt > 1e-4) {
                             const int N = static_cast<int>(std::floor(3.5 / dt));

                            for (int k = 0; k <= N; ++k)
                            {
                                const double t = k * dt;
                                if (t > 3.5) break;

                                const double ocx = circle.center.x + vx * t;
                                const double ocy = circle.center.y + vy * t;

                                const double var_x_pred = starting_cov_x + t * t * circle.var_vx;
                                const double var_y_pred = starting_cov_y + t * t * circle.var_vy;

                                const double var_pos_robot = sigma_rx*sigma_rx + sigma_ry*sigma_ry;
                                const double var_pos_obs   = std::max(var_x_pred, var_y_pred);
                                const double var_pos_total = var_pos_robot + var_pos_obs;
                                const double sigma_diff    = std::sqrt(var_pos_total + circle.var_r);

                                const double dx = cx - ocx;
                                const double dy = cy - ocy;
                                const double d_mean = std::sqrt(dx*dx + dy*dy);

                                const double R_mean = robot_r + circle.true_radius;

                                double p_t = pCircFromSigma(d_mean, sigma_diff, R_mean);

                                // --- Weighting based on robot reachability ---
                                const double dist_rob_obs = std::sqrt(std::pow(ocx - rx, 2) + std::pow(ocy - ry, 2));
                                const double v_max_robot = 1.0; 
                                const double max_reachable = v_max_robot * t;

                                double reachability_coeff = 1.0;
                                if (dist_rob_obs > max_reachable) {
                                    reachability_coeff = std::exp(-(dist_rob_obs - max_reachable));
                                }
                                p_t *= reachability_coeff;
                                
                                // Time decay factor from original code
                                p_t *= (1.0 - 0.0 * t); // Currently 0 coefficient

                                if (p_t > pColl_max) pColl_max = p_t;
                            }
                        }
                        
                        // Update moving map
                        int idx = ix + iy * W;
                        // moving_map_out is max over all moving obstacles
                        if (pColl_max > moving_map_out[idx]) {
                            moving_map_out[idx] = pColl_max;
                        }
                    }
                    else 
                    {
                        // STATIC
                        const double dist = std::hypot(cx - circle.center.x, cy - circle.center.y);
                        // Efficient sigma calculation
                        // Use the max of obstacle variances + robot variance
                        double sigma_obs = std::max(circle.var_x, circle.var_y);
                        double sigma_tot = std::sqrt(sigma_rx*sigma_rx + sigma_ry*sigma_ry + sigma_obs);
                        double sigma_diff = std::sqrt(sigma_tot*sigma_tot + circle.var_r); // + radius uncertainty? 
                        // In original pCircFromSigma, sigma_diff is passed directly.
                        
                        // Let's match original logic closer:
                        // "const double sigma_diff = std::sqrt(var_pos_total + circle.var_r);"
                        // var_pos_total = var_pos_robot + var_pos_obs
                        
                        double p = pCircFromSigma(dist, sigma_diff, robot_r + circle.true_radius);
                        pNoCollisionStatic *= (1.0 - p);
                    }
                    
                     if (pNoCollisionStatic < 1e-3) { pNoCollisionStatic = 0.0; break; }
                }
                }

            // VISIBILITY CHECK
            const double dx_cell = cx - rx;
            const double dy_cell = cy - ry;
            const double distCell = std::max(std::fabs(dx_cell), std::fabs(dy_cell));

            if (distCell > 0.3)
            {
                bool occluded = false;
                for (auto &seg : obstacles.segments) {
                    if (intersectsSegment(rx, ry, cx, cy, seg)) { occluded = true; break; }
                }
                if (!occluded) {
                    for (auto &circle : obstacles.circles) {
                        const float vx = circle.velocity.x;
                        const float vy = circle.velocity.y;
                        const float vel = std::sqrt(vx*vx + vy*vy);

                        if (vel > 0.2f) continue; // Skip moving obstacles for occlusion? Original code does this.

                        if (intersectsCircle(rx, ry, cx, cy, circle)) { occluded = true; break; }
                    }
                }
                if (occluded) {
                    int idx = ix + iy * W;
                    visible_mask[idx] = 0;
                }
            }

            // Final static map value
            int idx = ix + iy * W;
            collision_map[idx] = 1.0 - pNoCollisionStatic;
        }
    }

    return collision_map;
}



bool RiskCalculator::intersectsCircle(double rx, double ry,
                  double cx, double cy,
                  const obstacle_detector::CircleObstacle &circle) const
{
    // check if segment (rx,ry)->(cx,cy) intersects circle
    // Vector from robot to cell
    double dx = cx - rx;
    double dy = cy - ry;
    double seg_len_sq = dx*dx + dy*dy;
    if (seg_len_sq < 1e-6) return false;

    // Project circle center onto line defined by segment
    // Line: P(t) = R + t*(C-R)
    // t_proj = ((CircleCenter - R) . (C - R)) / |C-R|^2
    double ex = circle.center.x - rx;
    double ey = circle.center.y - ry;
    
    double t = (ex*dx + ey*dy) / seg_len_sq;

    // Check if projection is within segment bounds [0,1]
    // If not, the closest point is an endpoint. 
    // But we only care if the line segment *pierces* the circle.
    // If the circle is "behind" robot or "behind" cell, it doesn't block LOS to cell?
    // Actually, if t < 0, obstacle is behind robot. If t > 1, obstacle is behind cell.
    // We strictly check intersection with the segment itself.
    
    double t_clamped = std::max(0.0, std::min(1.0, t));
    
    double closest_x = rx + t_clamped * dx;
    double closest_y = ry + t_clamped * dy;
    
    double dist_sq = std::pow(closest_x - circle.center.x, 2) + std::pow(closest_y - circle.center.y, 2);
    
    // Check collision with true_radius (or slightly larger for occlusion safety?)
    // Using true_radius as per original code assumption
    return (dist_sq <= circle.true_radius * circle.true_radius);
}

bool RiskCalculator::intersectsSegment(double rx, double ry,
                   double cx, double cy,
                   const obstacle_detector::SegmentObstacle &seg) const
{
    // intersection of two segments:
    // Seg1: (rx,ry)->(cx,cy)
    // Seg2: seg.first -> seg.last
    
    double x1 = rx, y1 = ry;
    double x2 = cx, y2 = cy;
    double x3 = seg.first_point.x, y3 = seg.first_point.y;
    double x4 = seg.last_point.x,  y4 = seg.last_point.y;
    
    auto ccw = [](double ax, double ay, double bx, double by, double cx, double cy){
        return (cy - ay) * (bx - ax) > (by - ay) * (cx - ax);
    };
    
    return (ccw(x1,y1,x3,y3,x4,y4) != ccw(x2,y2,x3,y3,x4,y4)) && 
           (ccw(x1,y1,x2,y2,x3,y3) != ccw(x1,y1,x2,y2,x4,y4));
}

double RiskCalculator::probabilityInsideArea(double cx, double cy,
                             double sigma_x, double sigma_y,
                             const AreaInfo& area) const
{
    double x_min = area.center_x - area.width  / 2.0;
    double x_max = area.center_x + area.width  / 2.0;
    double y_min = area.center_y - area.height / 2.0;
    double y_max = area.center_y + area.height / 2.0;

    // Se sigma è ~0, trattiamo deterministicamente su quella dimensione
    const double eps = 1e-6;

    double Px, Py;

    if (sigma_x <= eps) {
        Px = (cx >= x_min && cx <= x_max) ? 1.0 : 0.0;
    } else {
        Px = Phi((x_max - cx) / sigma_x) - Phi((x_min - cx) / sigma_x);
    }

    if (sigma_y <= eps) {
        Py = (cy >= y_min && cy <= y_max) ? 1.0 : 0.0;
    } else {
        Py = Phi((y_max - cy) / sigma_y) - Phi((y_min - cy) / sigma_y);
    }

    return Px * Py;
}

std::vector<double> RiskCalculator::computeAreaMap(
    const nav_msgs::MapMetaData& info,
    const std::vector<AreaInfo>& area_info_list,
    double sigma_x, 
    double sigma_y,
    const tf2::Transform& T_map_odom
)
{
    const int W = info.width;
    const int H = info.height;
    std::vector<double> area_prob_map(W * H, 0.0);

    if (area_info_list.empty()) {
        return area_prob_map;
    }

    const double res = info.resolution;
    const double ox  = info.origin.position.x;
    const double oy  = info.origin.position.y;

    // 2) Per ogni cella: prendo il centro in ODOM, lo porto in MAP, e valuto le aree in MAP
    // Parallelization possible here
    for (unsigned int iy = 0; iy < H; ++iy) {
        for (unsigned int ix = 0; ix < W; ++ix) {

            // Centro cella in ODOM (fixed_frame_)
            const double cx_odom = ox + (ix + 0.5) * res;
            const double cy_odom = oy + (iy + 0.5) * res;

            tf2::Vector3 p_odom(cx_odom, cy_odom, 0.0);
            tf2::Vector3 p_map  = T_map_odom * p_odom;
            double cx_map = p_map.x();
            double cy_map = p_map.y();

            double pNoArea = 1.0;

            for (const auto& area : area_info_list) {
                // area è in MAP, quindi uso cx_map/cy_map
                const double pInside = probabilityInsideArea(cx_map, cy_map, sigma_x, sigma_y, area);
                pNoArea *= (1.0 - pInside);

                if (pNoArea < 1e-2) {  // early stop
                    pNoArea = 0.0;
                    break;
                }
            }

            const double pInsideAny = 1.0 - pNoArea;
            area_prob_map[ix + iy * W] = pInsideAny;
        }
    }

    return area_prob_map;
}


} // namespace DarkoRiskLocalMap
