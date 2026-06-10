#ifndef DARKO_RISK_MAPPER_RISK_CALCULATOR_H_
#define DARKO_RISK_MAPPER_RISK_CALCULATOR_H_

#include <vector>
#include <cmath>
#include <algorithm>
#include <deque>
#include <cstdint>

#include <obstacle_detector/Obstacles.h>
#include <nav_msgs/OccupancyGrid.h>
#include <tf2/LinearMath/Transform.h>

namespace DarkoRiskLocalMap
{

struct AreaInfo
{
  std::string label;
  double center_x{0.0};
  double center_y{0.0};
  double width{0.0};
  double height{0.0};
};

class RiskCalculator
{
public:
    RiskCalculator();
    ~RiskCalculator();

    /**
     * @brief Computes the collision probability map.
     * ...
     */
    std::vector<double> computeCollisionMap(
        const nav_msgs::MapMetaData& info,
        const obstacle_detector::Obstacles& obstacles,
        double robot_r,
        double sigma_rx, 
        double sigma_ry,
        std::vector<uint8_t>& visible_mask, 
        std::vector<double>& moving_map_out
    );

    /**
     * @brief Computes the area risk map.
     */
    std::vector<double> computeAreaMap(
        const nav_msgs::MapMetaData& info,
        const std::vector<AreaInfo>& area_info_list,
        double sigma_x, 
        double sigma_y,
        const tf2::Transform& T_map_odom
    );

    // Static math helpers
    static double Phi(double z);
    static double pointSegmentDistance(double x0, double y0, double x1, double y1, double x2, double y2);

    void setStaticObstacleDist(double dist) { static_obstacle_dist_ = dist; }
    void setStaticVelThresh(double thresh) { static_vel_thresh_ = thresh; }

    // Helper for BFS occlusion mask
    void buildNearOcclusionMask(
        int W, int H,
        const std::vector<uint8_t>& occluded,
        int R,
        int robot_x, int robot_y,
        std::vector<uint8_t>& near_occ
    ) const;

private:
    double static_obstacle_dist_{4.0};
    double static_vel_thresh_{0.04};

    // Helper methods internal to calculation
    double probabilityCollisionCircle(double cell_x, double cell_y,
                                      double sigma_rx, double sigma_ry,
                                      const obstacle_detector::CircleObstacle &circle,
                                      double robot_r) const;

    double probabilityCollisionSegment(double cell_x, double cell_y,
                                       double sigma_rx, double sigma_ry,
                                       const obstacle_detector::SegmentObstacle &segment,
                                       double robot_r) const;
    
    double probabilityInsideArea(double cx, double cy,
                                 double sigma_x, double sigma_y,
                                 const AreaInfo& area) const;

    bool intersectsCircle(double rx, double ry, double cx, double cy, const obstacle_detector::CircleObstacle &circle) const;
    bool intersectsSegment(double rx, double ry, double cx, double cy, const obstacle_detector::SegmentObstacle &seg) const;

};

} // namespace DarkoRiskLocalMap

#endif // DARKO_RISK_MAPPER_RISK_CALCULATOR_H_
