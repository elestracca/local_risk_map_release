#ifndef DARKO_RISK_MAPPER_RISK_LOCAL_MAP_LAYER_H_
#define DARKO_RISK_MAPPER_RISK_LOCAL_MAP_LAYER_H_

#include <ros/ros.h>
#include "math.h"
#include <iostream>


#include "geometry_msgs/PoseArray.h"
#include "geometry_msgs/PointStamped.h"
#include "geometry_msgs/PoseWithCovarianceStamped.h"

#include "nav_msgs/OccupancyGrid.h"
#include <geometry_msgs/Twist.h>
#include "nav_msgs/Odometry.h"
#include "obstacle_detector/Obstacles.h"
#include "sensor_msgs/LaserScan.h"
#include "laser_geometry/laser_geometry.h"
#include "message_filters/subscriber.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/message_filter.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.h"

#include <pcl_ros/point_cloud.h>
#include <pcl_ros/transforms.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/common/common.h>
#include <pcl/filters/filter.h>

#include <string>
#include <std_msgs/String.h>
#include <std_msgs/Float64MultiArray.h>
#include <unordered_set>

#include "darko_risk_mapper/actuation_uncertainty_estimator.h"


struct Obstacle
{
    double x;        // center mean (X axis)
    double y;        // center mean (Y axis)
    double sigma_x;  // std dev X
    double sigma_y;  // std dev Y
    double w;        // width
    double h;        // height
};

struct AreaInfo
{
  std::string label;
  double center_x{0.0};
  double center_y{0.0};
  double width{0.0};
  double height{0.0};
};

namespace DarkoRiskLocalMap
{

class RiskLocalMap
{
public:
  RiskLocalMap(ros::NodeHandle& nh, ros::NodeHandle& nh_local);
  ~RiskLocalMap();

private:
 
    ros::NodeHandle nh_;
    ros::NodeHandle nh_local_;
    
    ros::Publisher collision_risk_map_pub_,obj_map_pub_,localization_risk_map_pub_, risk_area_2_pub_, moving_map_pub_, actuation_debug_pub_;

    ros::Subscriber map_sub_, pose_sub_, amcl_pose_sub_, obstacles_sub_,localization_risk_map_sub_, area_info_sub_, cmd_vel_sub_;
    
    std::string localization_risk_map_topic, map_topic_, fixed_frame_, pose_topic_,obstacles_topic_, laser_topic_, area_info_topic_, obstacles_topic_1, cmd_vel_topic_;
    std::string actuation_debug_topic_;
    

    nav_msgs::OccupancyGrid map, localization_map, global_collision_risk_map_msg, collision_risk_map_msg, localization_risk_map_msg, obstacles_map, robot_map, area_risk_map_msg, moving_map_msg; 


    std::vector<float> obj_map, robot, global_map, area_prob_map;
    double tmp_val, tmp_val_1,local_map_resolution, h_robot, w_robot, dt;

    nav_msgs::Odometry robot_pose;
    ActuationUncertaintyEstimator estimator_;
    geometry_msgs::Twist last_cmd_;


    laser_geometry::LaserProjection projector_;

    std::unique_ptr<tf2_ros::Buffer> tf_;
    std::unique_ptr<tf2_ros::TransformListener> tfL_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tfB_;

    ros::Duration transform_timeout_, tf_buffer_dur_;
    
    std::unique_ptr<message_filters::Subscriber<sensor_msgs::LaserScan>> laser_sub_;
    std::unique_ptr<tf2_ros::MessageFilter<sensor_msgs::LaserScan>> laser_filters_;
    
    std::string amcl_pose_topic_;
    std::unordered_set<std::string> seen_area_msgs_;


    // Sigma from AMCL (map frame)
    double sigma_amcl_x_{0.0};
    double sigma_amcl_y_{0.0};
    bool amcl_received_{false};
    bool area_info_received_{false};
    int area_msgs_count_{0};
    int area_msgs_needed_{2};

    // Actuation sigma (odom)
    double sigma_act_{0.0};

    // Total sigma (to be used in the risk maps)
    double sigma_tot_x_{0.0};
    double sigma_tot_y_{0.0};

    double prev_origin_x_{0.0}, prev_origin_y_{0.0};
    bool origin_initialized_{false};
    double prev_rx_ = 0.0, prev_ry_ = 0.0;
    bool prev_robot_init_ = false;

    bool   act_use_sigma_vw_{true};
    bool   act_use_bias_{true};
    double act_bias_weight_{0.5};
    double act_L_{0.8};
    double act_tau_{1.2};

    // Raw actuation sigmas for per-cell computation
    double raw_sigma_v_{0.0};
    double raw_sigma_w_{0.0};
    double raw_bias_v_{0.0};
    double raw_bias_w_{0.0};
    double robot_linear_vel_{0.0};

    void MapCallback (const  nav_msgs::OccupancyGrid::ConstPtr& map_msg);
    void LocalizationRiskMapCallback (const  nav_msgs::OccupancyGrid::ConstPtr& map_msg);
    void AmclPoseCallback(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg);
    void PoseCallback (const nav_msgs::Odometry::ConstPtr& msg);
    void CmdVelCallback (const geometry_msgs::Twist::ConstPtr& msg);
    void ObstaclesCallback(const obstacle_detector::Obstacles::ConstPtr& msg);

    void UpdateMapOrigins();
    void InitLocalMaps();
    void LaserCallback (const  sensor_msgs::LaserScan::ConstPtr& scan_msg);
    void GenerateObstacleUncertaintyMap();

    void BuildMap();
    void GenerateEmptyLocalMaps();
    void ComputeRobotFilterMap();
    void ComputeLocalizationRiskMap();
    void ComputeLidarMap();
    void ComputeObstaclesOccupancyMap();
    void ComputeLidarMapWithInflation(float r_robot, float sigma_robot);
    void ComputeObstacleMapAtTime(float dt_, float x, float y, float vx, float vy, float w_obstacle, float h_obstacle, float sigma_x, float sigma_y);
    void FillData(nav_msgs::OccupancyGrid& empty_map, int side_x, int side_y, float map_resolution);
    void InflateLidarObstacles(float inflation_radius);
    
    std::vector<double> computeAreaMap(double sigma_x, double sigma_y);

    double GetDistance(float x, float y, float r_x, float r_y);
    float ComputeRisk(int i_x, int i_y);
    float ComputeProbability(float cx_,float cy_,float px_, float py_ ,float width, float height, float sigma_x, float sigma_y);
    float ComputeProbabilityPoint(float cx_,float cy_, float px, float py, float sigma_x, float sigma_y);
    float ComputeProbabilityRobot(float cx, float cy, float px, float py, float robot_radius, float sigma_x, float sigma_y);
    //Gaussian distribution function
    float Probability (float xe, float xe_, float mean, float sd);
    bool isValidLocal(int i_x, int i_y, int index);
    bool isFreeInGlobalCostmap(double wx, double wy, int threshold = 10) const;

    double alpha, v_min, w_min;
    double actuation_lookahead_m_{0.8};
    double act_tau_L_{1.2};
    bool actuation_use_sigma_vw_{true};
    double actuation_v_floor_{0.1};
    bool publish_actuation_debug_{true};
    double moving_segment_clear_radius_{0.8};  // [m] segments within this radius of a moving circle are discarded

    /// Computes the standard Normal CDF
    double Phi(double z) const;

    /// Probability that |X - mean| <= A, for X ~ N(mean, sigma^2)
    double probAbsLeA(double A, double mean, double sigma) const;

   double probabilityCollisionCircle(double cell_x,
                                         double cell_y,
                                         double sigma_rx,
                                         double sigma_ry,
                                         const obstacle_detector::CircleObstacle &circle,
                                         double robot_r) const;
   double probabilityCollisionSegment(double cell_x,
                                          double cell_y,
                                          double sigma_rx,
                                          double sigma_ry,
                                          const obstacle_detector::SegmentObstacle &segment,
                                          double robot_r) const;
                                         
  double pointSegmentDistance(double x0, double y0, double x1, double y1, double x2, double y2) const;     
  
  double probabilityInsideArea(double cx, double cy,
                             double sigma_x, double sigma_y,
                             const AreaInfo& area) const;                     


    std::vector<double> computeCollisionMap(double robot_r, double sigma_rx, double sigma_ry,
                                        std::vector<uint8_t>& visible_mask,
                                        std::vector<double>& moving_map_out);

                                            


    std::vector<AreaInfo> area_info_list_;
    void AreaInfoCallback(const std_msgs::String::ConstPtr& msg);
    double max_dist, l_robot;
    double radius_search;
    int num_cell;

    float resolution, origin_x, origin_y;
    int w, h;

    float sigmaX_0, sigmaY_0, sigma_0;

    int last_shift_x_ = 0;
    int last_shift_y_ = 0;

        
    obstacle_detector::Obstacles all_obstacles;

    bool   processing, pose_received, map_received, scan_received, localization_map_received, obstacles_received ;

    bool intersectsCircle(double rx, double ry,
                      double cx, double cy,
                      const obstacle_detector::CircleObstacle &circle);

    bool intersectsSegment(double rx, double ry,
                       double cx, double cy,
                       const obstacle_detector::SegmentObstacle &seg);                  

};

} // end namespace

#endif //DARKO_RISK_MAPPER_RISK_LOCAL_MAP_LAYER_H_
