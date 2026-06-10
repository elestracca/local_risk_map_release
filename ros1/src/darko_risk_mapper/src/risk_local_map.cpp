#include "darko_risk_mapper/risk_local_map.h" 
#include <vector>
#include <cmath>
#include <algorithm>
#include <queue>
#include <deque>
#include <cstdint>
#include <obstacle_detector/Obstacles.h>



using namespace std;
using namespace DarkoRiskLocalMap;

static inline int idx(int x, int y, int W) { return x + y * W; }

static void buildNearOccludedMaskBFS_Directional(
    int W, int H,
    const std::vector<uint8_t>& occluded,   // 1 = occluded cell
    int R,                                  // radius in grid steps
    int robot_x, int robot_y,               // robot cell (e.g. W/2, H/2)
    std::vector<uint8_t>& near_occluded     // output: 1 = near occluded (includes occluded)
){
    near_occluded.assign(W * H, 0);

    if ((int)occluded.size() != W * H) return;

    if (R <= 0) {
        near_occluded = occluded;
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
            near_occluded[i] = 1;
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

    auto push_if_better = [&](int cur_i, int n_i, int nd){
        if (nd > R) return;
        if (nd >= dist[n_i]) return;

        const int sid = seed_id[cur_i];          // inherit seed from current
        if (sid < 0) return;

        // Directional filter: only mark cells "behind" the occluder wrt robot
        if (!isBehindSeedWrtRobot(sid, n_i)) return;

        dist[n_i] = nd;
        seed_id[n_i] = sid;
        near_occluded[n_i] = 1;
        q.push_back(n_i);
    };

    while (!q.empty()) {
        const int cur = q.front(); q.pop_front();
        const int d = dist[cur];
        if (d >= R) continue;

        const int x = cur % W;
        const int y = cur / W;

        // 4-neighborhood
        if (x > 0)     push_if_better(cur, cur - 1, d + 1);
        if (x + 1 < W) push_if_better(cur, cur + 1, d + 1);
        if (y > 0)     push_if_better(cur, cur - W, d + 1);
        if (y + 1 < H) push_if_better(cur, cur + W, d + 1);
    }
}

static void buildNearOccludedMaskBFS(
    int W, int H,
    const std::vector<uint8_t>& occluded,   // 1 = occlusa
    int R,
    std::vector<uint8_t>& near_occluded     // output: 1 = vicino a occlusa (include le occluse)
){
    near_occluded.assign(W*H, 0);
    if (R <= 0) {
        near_occluded = occluded; // solo le occluse
        return;
    }

    // distanza in passi (int16 va bene se mappe non enormi)
    const int INF = 1e9;
    std::vector<int> dist(W*H, INF);
    std::deque<int> q;

    // multi-source init
    for (int i = 0; i < W*H; ++i) {
        if (occluded[i]) {
            dist[i] = 0;
            near_occluded[i] = 1;
            q.push_back(i);
        }
    }

    auto push_if_better = [&](int ni, int nd){
        if (nd < dist[ni] && nd <= R) {
            dist[ni] = nd;
            near_occluded[ni] = 1;
            q.push_back(ni);
        }
    };

    while (!q.empty()) {
        int i = q.front(); q.pop_front();
        int d = dist[i];
        if (d >= R) continue;

        int x = i % W;
        int y = i / W;

        // 4-neigh
        if (x > 0)     push_if_better(i - 1, d + 1);
        if (x + 1 < W) push_if_better(i + 1, d + 1);
        if (y > 0)     push_if_better(i - W, d + 1);
        if (y + 1 < H) push_if_better(i + W, d + 1);
    }
}

pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_laser_cloud (new pcl::PointCloud<pcl::PointXYZ>);

RiskLocalMap::RiskLocalMap(ros::NodeHandle& nh, ros::NodeHandle& nh_local) : nh_(nh), nh_local_(nh_local) {
    
     
    nh_local_.param<string>("map_topic",map_topic_,"/darko/move_base/global_costmap/costmap");
    nh_local_.param<string>("localization_risk_map_topic",localization_risk_map_topic,"/darko/map");
    //nh_local_.param<string>("pose_topic",pose_topic_,"/robot/mcl_pose_estimate ");
    nh_local_.param<string>("pose_topic",pose_topic_,"/darko/robotnik_base_control/odom");
    nh_local_.param<string>("global_frame",fixed_frame_,"darko/odom");
    //nh_local_.param<string>("obstacles_topic",obstacles_topic_,"/groundtruth/scene_objects");
    
    // nh_local_.param<string>("obstacles_topic",obstacles_topic_,"/darko/objects_tracked");
    nh_local_.param<string>("obstacles_topic_1",obstacles_topic_1,"/tracked_obstacles");

    // nh_local_.param<string>("laser_topic_",laser_topic_,"/darko/merged_laser/scan");
    nh_local_.param<string>("area_info_topic",area_info_topic_,"/darko/area_info");
    nh_local_.param<string>("cmd_vel_topic",cmd_vel_topic_,"/nominal_cmd_vel");
    nh_local_.param<string>("actuation_debug_topic", actuation_debug_topic_, "/darko/actuation_debug");

    
    nh_local_.param("robot_width", w_robot, 0.78);
    nh_local_.param("robot_height", h_robot,0.98);
    nh_local_.param("local_map_dim", max_dist, 3.5);
    nh_local_.param("local_map_res", local_map_resolution, 0.05);
    nh_local_.param("transform_timeout", tmp_val, 5.);
    nh_local_.param("tf_buffer_duration", tmp_val_1, 10.);

    nh_local_.param<double>("actuation_alpha", alpha, 0.2);
    nh_local_.param("actuation_v_min", v_min, 0.05);
    nh_local_.param("actuation_w_min", w_min, 0.05);

    nh_local_.param("actuation_use_sigma_vw", actuation_use_sigma_vw_, true);
    nh_local_.param("actuation_v_floor", actuation_v_floor_, 0.1);
    nh_local_.param("publish_actuation_debug", publish_actuation_debug_, true);
    nh_local_.param("actuation_use_sigma_vw", act_use_sigma_vw_, true);
    nh_local_.param("actuation_use_bias", act_use_bias_, true);
    nh_local_.param("actuation_bias_weight", act_bias_weight_, 0.5);  // kappa in [0,1]
    nh_local_.param("actuation_lookahead_m", act_L_, 0.5);
    nh_local_.param("actuation_tau_L", act_tau_, 1.0);
    nh_local_.param("moving_segment_clear_radius", moving_segment_clear_radius_, 0.8);
    estimator_ = ActuationUncertaintyEstimator();
    estimator_.setNeutralSigmas(v_min, w_min);
    estimator_.setCovDecayRate(alpha);
    estimator_.setMinSamples(5);
    estimator_.setRelativeVelocityFloor(actuation_v_floor_);

    //Subscriber 
    nh_local_.param<std::string>("amcl_pose_topic", amcl_pose_topic_, "/darko/amcl_pose");
    amcl_pose_sub_ = nh_.subscribe(amcl_pose_topic_, 10, &RiskLocalMap::AmclPoseCallback, this);
    pose_sub_ = nh_.subscribe(pose_topic_, 100, &RiskLocalMap::PoseCallback,this);
	map_sub_ = nh_.subscribe<nav_msgs::OccupancyGrid> (map_topic_, 1, &RiskLocalMap::MapCallback, this);
    localization_risk_map_sub_ = nh_.subscribe<nav_msgs::OccupancyGrid> (localization_risk_map_topic, 1, &RiskLocalMap::LocalizationRiskMapCallback, this);
   
    cmd_vel_sub_ = nh_.subscribe<geometry_msgs::Twist> (cmd_vel_topic_, 1, &RiskLocalMap::CmdVelCallback, this);
    // obstacles_sub_ = nh_.subscribe<darko_risk_map_msgs::Objects>(obstacles_topic_, 1, &RiskLocalMap::ObstaclesCallback, this);
    //obstacles_sub_ = nh_.subscribe<darko_perception_msgs::SceneObjects>(obstacles_topic_, 1, &RiskLocalMap::ObstaclesCallback, this);
    obstacles_sub_ = nh_.subscribe<obstacle_detector::Obstacles>(obstacles_topic_1, 1, &RiskLocalMap::ObstaclesCallback, this);

    area_info_sub_ = nh_.subscribe(area_info_topic_, 10, &RiskLocalMap::AreaInfoCallback, this);




    transform_timeout_ = ros::Duration(tmp_val);
    tf_buffer_dur_ = ros::Duration(tmp_val_1);
    tf_ = std::make_unique<tf2_ros::Buffer>(ros::Duration(tf_buffer_dur_));
    tfL_ = std::make_unique<tf2_ros::TransformListener>(*tf_);
    tfB_ = std::make_unique<tf2_ros::TransformBroadcaster>();
    
    // laser_sub_ = std::make_unique<message_filters::Subscriber<sensor_msgs::LaserScan>>(nh_,laser_topic_ , 10);
    // laser_filters_ = std::make_unique<tf2_ros::MessageFilter<sensor_msgs::LaserScan>>(*laser_sub_, *tf_, fixed_frame_, 10, nh_);
    // laser_filters_->registerCallback(boost::bind(&RiskLocalMap::LaserCallback, this, _1));
    

    //Publisher
	collision_risk_map_pub_ = nh_.advertise<nav_msgs::OccupancyGrid> ("/darko/collision_risk_map", 1);
	localization_risk_map_pub_ = nh_.advertise<nav_msgs::OccupancyGrid> ("/darko/localization_risk_map", 1);
    risk_area_2_pub_ = nh_.advertise<nav_msgs::OccupancyGrid> ("/darko/risk_area_2", 1);
	obj_map_pub_ = nh_.advertise<nav_msgs::OccupancyGrid> ("/darko/obj_occ_map", 1);
    moving_map_pub_ = nh_.advertise<nav_msgs::OccupancyGrid> ("/darko/moving_obstacles_map", 1);
    if (publish_actuation_debug_) {
        actuation_debug_pub_ = nh_.advertise<std_msgs::Float64MultiArray>(actuation_debug_topic_, 10);
    }


	map_received = false;
    pose_received = false;
    scan_received = false;
    localization_map_received = false;
    processing = false;

    obstacles_received = false;
    l_robot = w_robot; // for the integration?
    // l_robot=std::sqrt(w_robot*w_robot + h_robot*h_robot);
	BuildMap();
}

void RiskLocalMap::AreaInfoCallback(const std_msgs::String::ConstPtr& msg) {
    if (area_info_received_) return;

    std::istringstream ss(msg->data);
    std::string line;
    AreaInfo area;
    // Leggi il messaggio riga per riga
    while (std::getline(ss, line)) {
        if (line.empty()) continue;

        
        // Usa un istringstream per la singola riga
        std::istringstream line_ss(line);
        std::string label_part;
        std::getline(line_ss, label_part, ':');
        area.label = label_part;

        std::string values_part;
        std::getline(line_ss, values_part);

        if (4 == std::sscanf(values_part.c_str(),
                             " Center=(%lf, %lf), Width=%lf, Height=%lf",
                             &area.center_x, &area.center_y, &area.width, &area.height)) {
            
            area_info_list_.push_back(area);
            // ROS_INFO("Parsed from multi-line: %s", area.label.c_str());
        }
    }

    // Controlla se hai tutto quello che ti serve
    if (area_info_list_.size() >= 2) {
        area_info_received_ = true;
        area_info_sub_.shutdown();
    }
}


double RiskLocalMap::GetDistance(float x, float y, float r_x, float r_y)
{
    return sqrt((x-r_x)*(x-r_x)+(y-r_y)*(y-r_y));
}

// void RiskLocalMap::LaserCallback (const  sensor_msgs::LaserScan::ConstPtr& scan_msg)
// {
//     scan_received = true;
//     sensor_msgs::LaserScan scan_data = *scan_msg;
//     //crop laser data
// 	for(int i = 0; i <  scan_data.ranges.size(); i++)
// 	{
// 		if(scan_data.ranges[i] >= max_dist)scan_data.ranges[i]= NAN;
// 	}
//     sensor_msgs::PointCloud2 cloud;
//     sensor_msgs::PointCloud2 scan_cloud;
//     cloud.header = scan_data.header;
 
//     projector_.transformLaserScanToPointCloud(scan_data.header.frame_id, scan_data, cloud, *tf_);   
//     pcl_ros::transformPointCloud(fixed_frame_,cloud,scan_cloud,*tf_);
    
//     pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_laser_cloud_pre (new pcl::PointCloud<pcl::PointXYZ>);

//     pcl::fromROSMsg(scan_cloud, *pcl_laser_cloud_pre); 
	

// 	pcl_laser_cloud_pre->is_dense = false;

// 	std::vector<int> ind;
// 	pcl::removeNaNFromPointCloud(*pcl_laser_cloud_pre, *pcl_laser_cloud, ind);
// }

// void RiskLocalMap::ObstaclesCallback(const darko_risk_map_msgs::Objects::ConstPtr& msg)
// {
//     all_obstacles.objects.clear();

//     if(msg->objects.size() > 0 )
//     {
//         //dividere tra statici e dinamici e 
//         for(auto object : msg->objects)
//         {
//             double d = GetDistance(object.position.x,object.position.y,robot_pose.pose.pose.position.x,robot_pose.pose.pose.position.y);
//             if(d <= 4)
//             {
//                 all_obstacles.objects.push_back(object);
    
//             }
//         }
//     }
//     obstacles_received = true;
// }

void RiskLocalMap::ObstaclesCallback(const obstacle_detector::Obstacles::ConstPtr& msg) {
    all_obstacles.circles.clear(); 
    all_obstacles.segments.clear();

    // Supponiamo di avere la posizione del robot aggiornata in `robot_pose`
    double robot_x = robot_pose.pose.pose.position.x;
    double robot_y = robot_pose.pose.pose.position.y;

    if (msg->circles.size() > 0) {
        for (const auto& circle : msg->circles) {
            // Calcola la distanza tra il centro dell'ostacolo e il robot
            double distance = GetDistance(circle.center.x, circle.center.y, robot_x, robot_y);

            // Per ostacoli dinamici la soglia è più ampia: con orizzonte 3.5s e v_max=0.8 m/s
            // la posizione predetta può ricadere nella mappa anche se l'ostacolo è ancora fuori.
            // max_dist_dyn = local_map_dim + v_max * t_horizon = 3.5 + 0.8*3.5 ≈ 6.3m → 7.0m
            const float raw_vel = std::sqrt(circle.velocity.x * circle.velocity.x +
                                            circle.velocity.y * circle.velocity.y);
            const double max_dist = (raw_vel > 0.2f) ? 7.0 : 4.0;

            if (distance - circle.radius > max_dist)
                continue;

            // check su global costmap
            bool free_cell = isFreeInGlobalCostmap(circle.center.x,
                                                circle.center.y,
                                                10);

            obstacle_detector::CircleObstacle filtered = circle;

            if (!free_cell) {
                // trattalo come statico
                filtered.velocity.x = 0.0;
                filtered.velocity.y = 0.0;
                filtered.var_vx = 0.0;
                filtered.var_vy = 0.0;
            }

            all_obstacles.circles.push_back(filtered);
            }
    }

    if (msg->segments.size() > 0) {
        // Build list of moving circle centers to filter out nearby segments.
        // Segments within moving_segment_clear_radius_ of a moving circle are
        // discarded from all_obstacles entirely (not used for static risk OR occlusion).
        for (const auto& segment : msg->segments) {
            auto first_point = segment.first_point;
            auto last_point  = segment.last_point;

            double distance = RiskLocalMap::pointSegmentDistance(
                robot_x, robot_y, first_point.x, first_point.y, last_point.x, last_point.y);

            if (distance > 4.0) continue;

            // Check if this segment is too close to any moving circle
            bool near_moving = false;
            for (const auto& circle : all_obstacles.circles) {
                const float vx  = circle.velocity.x;
                const float vy  = circle.velocity.y;
                const float vel = std::sqrt(vx * vx + vy * vy);
                if (vel <= 0.2f) continue;  // skip static circles

                const double dist_to_seg = RiskLocalMap::pointSegmentDistance(
                    circle.center.x, circle.center.y,
                    first_point.x, first_point.y,
                    last_point.x, last_point.y);

                if (dist_to_seg < moving_segment_clear_radius_ + circle.true_radius) {
                    near_moving = true;
                    break;
                }
            }

            if (!near_moving) {
                all_obstacles.segments.push_back(segment);
            }
        }
    }

    obstacles_received = true; // Flag per indicare che abbiamo ricevuto ostacoli
}


void RiskLocalMap::LocalizationRiskMapCallback(const nav_msgs::OccupancyGrid::ConstPtr &msg_map) 
{
    localization_map_received = true;
	localization_map = *msg_map;

}

void RiskLocalMap::CmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg)
{
    last_cmd_ = *msg;
    estimator_.setLastCmd(*msg);
}

void RiskLocalMap::PoseCallback (const nav_msgs::Odometry::ConstPtr& msg)
{

    pose_received = true;
    robot_pose.pose.pose.position.x = msg->pose.pose.position.x;
    robot_pose.pose.pose.position.y = msg->pose.pose.position.y;
    robot_pose.pose.pose.orientation = msg->pose.pose.orientation;
    estimator_.updateFromOdom(*msg);

    const double sigma_v = estimator_.getSigmaV();
    const double sigma_w = estimator_.getSigmaW();

    const double bias_v  = estimator_.getBiasV();
    const double bias_w  = estimator_.getBiasW();

    // Store raw values for per-cell sigma computation in computeCollisionMap
    raw_sigma_v_ = sigma_v;
    raw_sigma_w_ = sigma_w;
    raw_bias_v_  = bias_v;
    raw_bias_w_  = bias_w;
    robot_linear_vel_ = std::fabs(msg->twist.twist.linear.x);

    const double L   = act_L_;
    const double tau = act_tau_;

    // Spread (variabilità attorno al bias)
    const double sig_trans   = sigma_v * tau;   // [m]
    const double sig_ang_lat = L * sigma_w;     // [m]
    const double sig_lat     = std::sqrt(sig_trans*sig_trans + sig_ang_lat*sig_ang_lat);

    // Shift (errore sistematico). Nota: qui uso il valore assoluto -> scalare (se vuoi direzione, lo gestiamo dopo)
    const double mu_lat = (tau * bias_v) + (L * bias_w);  // [m], signed
    const double mu_lat_abs = std::fabs(mu_lat);

    // Combinazione controllata (non “torno come prima”):
    // sigma_eff = sqrt(sig_lat^2 + (kappa*|mu_lat|)^2)
    double sigma_lat_eff = sig_lat;
    if (act_use_bias_)
    {
    const double kappa = std::max(0.0, std::min(1.0, act_bias_weight_));
    sigma_lat_eff = std::sqrt(sig_lat*sig_lat + (kappa*mu_lat_abs)*(kappa*mu_lat_abs));
    }

    // (opzionale ma consigliato) floor minimo per evitare mappe che collassano
    sigma_lat_eff = std::max(sigma_lat_eff, 1e-4);

    // usa questo come sigma “circolare” laterale
    sigmaX_0 = sigma_lat_eff;
    sigmaY_0 = sigma_lat_eff;

    // ROS_INFO_THROTTLE(0.5,
    // "actuation sigma_v=%.4f bias_v=%.4f sigma_w=%.4f bias_w=%.4f L=%.2f tau=%.2f kappa=%.2f sig_lat=%.4f mu_lat=%.4f sigma_lat=%.4f",
    // sigma_v, bias_v, sigma_w, bias_w, L, tau, act_bias_weight_, sig_lat, mu_lat, sigma_lat_eff);

    if (publish_actuation_debug_) {
        std_msgs::Float64MultiArray msg_dbg;
        // data order: [cmd_v, cmd_w, sigma_v, sigma_w, k_v_rel, k_w_per_m, bias_v, bias_w]
        msg_dbg.data.clear();
        msg_dbg.data.reserve(8);
        msg_dbg.data.push_back(last_cmd_.linear.x);
        msg_dbg.data.push_back(last_cmd_.angular.z);
        msg_dbg.data.push_back(sigma_v);
        msg_dbg.data.push_back(sigma_w);
        msg_dbg.data.push_back(estimator_.getKVRel());
        msg_dbg.data.push_back(estimator_.getKWPerM());
        msg_dbg.data.push_back(bias_v);
        msg_dbg.data.push_back(bias_w);
        actuation_debug_pub_.publish(msg_dbg);
    }
    // const auto cov = estimator_.getPoseCov();  // Pxx,Pxy,Pyy,Ptt

    // const double var_pos_max = maxEigenvalue2x2(cov.Pxx, cov.Pxy, cov.Pyy);
    // const double sigma_pos = std::sqrt(std::max(0.0, var_pos_max));
    // const double sigma_theta = std::sqrt(std::max(0.0, cov.Ptt));

    // const double r = 0.63;
    // const double sigma_lat = std::sqrt(sigma_pos*sigma_pos + (r*sigma_theta)*(r*sigma_theta));

    // sigmaX_0 = sigma_lat;
    // sigmaY_0 = sigma_lat;
    // std::cout<< "sigma V, sigma W, sigmaposetrace, sigmatheta" << estimator_.getSigmaV() << estimator_.getSigmaW() << estimator_.getSigmaPosTrace() << estimator_.getSigmaTheta() << std::endl;

    //std::cout << "Sigma 0: " << sigma_0 << std::endl; 


}

void RiskLocalMap::MapCallback(const nav_msgs::OccupancyGrid::ConstPtr &msg_map) {
	map_received = true;
	map = *msg_map;
	resolution = map.info.resolution;
	origin_x = map.info.origin.position.x;
	origin_y = map.info.origin.position.y;
	w = map.info.width;
	h = map.info.height;
    num_cell = msg_map->data.size();

}

void RiskLocalMap::AmclPoseCallback(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg)
{
    // covarianza 6x6 row-major: xx è [0], yy è [7]
    const double var_x = msg->pose.covariance[0];
    const double var_y = msg->pose.covariance[7];

    sigma_amcl_x_ = (var_x > 0.0) ? std::sqrt(var_x) : 0.0;
    sigma_amcl_y_ = (var_y > 0.0) ? std::sqrt(var_y) : 0.0;

    amcl_received_ = true;
}

static void shiftGrid(nav_msgs::OccupancyGrid& grid, int shift_x, int shift_y, int8_t fill_value)
{
    const int W = static_cast<int>(grid.info.width);
    const int H = static_cast<int>(grid.info.height);
    if (W <= 0 || H <= 0) return;

    // Se lo shift è enorme, tanto vale resettare tutto
    if (std::abs(shift_x) >= W || std::abs(shift_y) >= H) {
        std::fill(grid.data.begin(), grid.data.end(), fill_value);
        return;
    }

    std::vector<int8_t> old = grid.data; // copia
    std::fill(grid.data.begin(), grid.data.end(), fill_value);

    for (int y = 0; y < H; ++y) {
        int ys = y - shift_y;
        if (ys < 0 || ys >= H) continue;

        for (int x = 0; x < W; ++x) {
            int xs = x - shift_x;
            if (xs < 0 || xs >= W) continue;

            grid.data[x + y * W] = old[xs + ys * W];
        }
    }
}

namespace {
constexpr int8_t kCollisionUnobservedPrior = 0;  // 0.1 on a [0,100] map
}


void RiskLocalMap::FillData(nav_msgs::OccupancyGrid& empty_map, int side_x, int side_y, float map_resolution)
{
    empty_map.info.width = 2*side_x;
    empty_map.info.height = 2*side_y;
    empty_map.info.resolution = map_resolution;
    empty_map.info.origin.position.x = robot_pose.pose.pose.position.x - side_x*empty_map.info.resolution;
    empty_map.info.origin.position.y = robot_pose.pose.pose.position.y - side_y*empty_map.info.resolution;
    empty_map.info.origin.orientation.x = 0;
    empty_map.info.origin.orientation.y = 0;
    empty_map.info.origin.orientation.z = 0;
    empty_map.info.origin.orientation.w = 1;
            
    empty_map.data.resize(empty_map.info.width*empty_map.info.height);
    fill(empty_map.data.begin(), empty_map.data.end(), 0);
}

void RiskLocalMap::InitLocalMaps()
{
    // 1. Calcola le dimensioni fisse
    int side_x = max_dist / local_map_resolution;
    int side_y = max_dist / local_map_resolution;
    
    int width = 2 * side_x;
    int height = 2 * side_y;
    int num_cells = width * height;

    // 2. Configura le proprietà fisse per TUTTE le mappe
    // Funzione lambda per non ripetere codice
    auto configure_map = [&](nav_msgs::OccupancyGrid& map) {
        map.info.width = width;
        map.info.height = height;
        map.info.resolution = local_map_resolution;
        map.info.origin.orientation.w = 1.0; // Nessuna rotazione
        map.data.resize(num_cells);          // Alloca la memoria ORA
        std::fill(map.data.begin(), map.data.end(), 0); // Pulisci
    };

    configure_map(localization_risk_map_msg);
    configure_map(collision_risk_map_msg);
    configure_map(area_risk_map_msg);
    configure_map(moving_map_msg);
    
    // Anche obj_map se la usi come griglia
    // configure_map(obj_map); 
    
    // ROS_INFO("Mappe locali inizializzate: %dx%d celle (%.2f m)", width, height, local_map_resolution);
}

void RiskLocalMap::UpdateMapOrigins()
{
    const double rx = robot_pose.pose.pose.position.x;
    const double ry = robot_pose.pose.pose.position.y;

    const double new_origin_x =
        rx - (localization_risk_map_msg.info.width  * local_map_resolution / 2.0);
    const double new_origin_y =
        ry - (localization_risk_map_msg.info.height * local_map_resolution / 2.0);

    // Calcola shift in celle SOLO quando il robot si è mosso abbastanza
    int shift_x = 0, shift_y = 0;

    if (!origin_initialized_) {
        origin_initialized_ = true;
        prev_origin_x_ = new_origin_x;
        prev_origin_y_ = new_origin_y;
        last_shift_x_ = 0;
        last_shift_y_ = 0;

    } else {
        const double dx_m = new_origin_x - prev_origin_x_;
        const double dy_m = new_origin_y - prev_origin_y_;

        // shift in celle (round al più vicino intero)
        shift_x = -static_cast<int>(std::llround(dx_m / local_map_resolution));
        shift_y = -static_cast<int>(std::llround(dy_m / local_map_resolution));

        // Se lo shift è 0 celle, NON tocchiamo la data (niente reset)
        if (shift_x != 0 || shift_y != 0) {
            // IMPORTANTISSIMO: qui scegli cosa “persist” e cosa no
            // Io persisterei SOLO localization_risk_map_msg.
            shiftGrid(localization_risk_map_msg, shift_x, shift_y, -1);
            shiftGrid(collision_risk_map_msg,     shift_x, shift_y,  -1);
            shiftGrid(moving_map_msg,             shift_x, shift_y,  -1);
            // se vuoi persistere anche altre mappe, aggiungile:
            // shiftGrid(area_risk_map_msg, shift_x, shift_y, 0);
            // collision la ricalcoli ogni ciclo -> di solito NON serve persisterla
        }

        prev_origin_x_ = new_origin_x;
        prev_origin_y_ = new_origin_y;
        last_shift_x_ = shift_x;
        last_shift_y_ = shift_y;

    }

    ros::Time now = ros::Time::now();

    auto update_header = [&](nav_msgs::OccupancyGrid& map) {
        map.info.origin.position.x = new_origin_x;
        map.info.origin.position.y = new_origin_y;
        map.header.stamp = now;
        map.header.frame_id = fixed_frame_;
    };

    update_header(localization_risk_map_msg);
    update_header(collision_risk_map_msg);
    update_header(area_risk_map_msg);
    update_header(moving_map_msg);
}

void RiskLocalMap::GenerateEmptyLocalMaps()
{
    int rescale = ceil(local_map_resolution/resolution);
   
    int side_x = max_dist/local_map_resolution;
    int side_y = max_dist/local_map_resolution;

    //deve avere per forza la stessa risoluzione della mappa 
    FillData(localization_risk_map_msg, side_x, side_y, local_map_resolution);

    FillData(collision_risk_map_msg, side_x, side_y, local_map_resolution);
    std::fill(collision_risk_map_msg.data.begin(), collision_risk_map_msg.data.end(), kCollisionUnobservedPrior);

    FillData(area_risk_map_msg, side_x, side_y,local_map_resolution);
    
    // std::vector<float> Init_objs (obstacles_map.info.width*obstacles_map.info.height,0); 

    // obj_map = Init_objs;
    


}

void RiskLocalMap::ComputeLocalizationRiskMap()
{
    const float local_origin_x = localization_risk_map_msg.info.origin.position.x;
    const float local_origin_y = localization_risk_map_msg.info.origin.position.y;
    const int local_w = localization_risk_map_msg.info.width;
    const int local_h = localization_risk_map_msg.info.height;
    const float local_res = localization_risk_map_msg.info.resolution;

    const float global_origin_x = localization_map.info.origin.position.x;
    const float global_origin_y = localization_map.info.origin.position.y;
    const float global_res = localization_map.info.resolution;
    const int global_w = localization_map.info.width;
    const int global_h = localization_map.info.height;

    for (int ly = 0; ly < local_h; ++ly) {
        for (int lx = 0; lx < local_w; ++lx) {

            const int i = lx + ly * local_w;

            const float wx = local_origin_x + (lx + 0.5f) * local_res;
            const float wy = local_origin_y + (ly + 0.5f) * local_res;

            const int gx = static_cast<int>((wx - global_origin_x) / global_res);
            const int gy = static_cast<int>((wy - global_origin_y) / global_res);

            if (gx >= 0 && gx < global_w && gy >= 0 && gy < global_h) {
                const int gi = gx + gy * global_w;
                const int8_t gval = localization_map.data[gi];

                // aggiorna SOLO se global ha informazione (non unknown)
                if (gval != -1) {
                    localization_risk_map_msg.data[i] = gval;
                }
                // else: mantieni valore precedente (memoria)
            }
            // fuori dal global: mantieni valore precedente (memoria)
        }
    }
}


bool RiskLocalMap::intersectsSegment(double rx, double ry,
                       double cx, double cy,
                       const obstacle_detector::SegmentObstacle &seg)
{
    double x1 = seg.first_point.x;
    double y1 = seg.first_point.y;
    double x2 = seg.last_point.x;
    double y2 = seg.last_point.y;

    // parametrize robot cell line: R(t) = (rx, ry) + t*((cx-rx), (cy-ry)), t in [0,1]
    // parametrize segment line: S(u) = (x1, y1) + u*((x2 - x1),(y2 - y1)), u in [0,1]

    double rdx = (cx - rx);
    double rdy = (cy - ry);
    double sdx = (x2 - x1);
    double sdy = (y2 - y1);

    double denom = rdx * sdy - rdy * sdx;

    // if denom ~ 0 => parallel
    if (std::fabs(denom) < 1e-9)
        return false;

    double t = ((x1 - rx) * sdy - (y1 - ry) * sdx) / denom;
    double u = ((x1 - rx) * rdy - (y1 - ry) * rdx) / denom;

    // valid intersection if:
    //   0 < t < 1 (line robot->cella meet it)
    //   0 <= u <= 1 (intersection inside the segment)
    if (t > 0.0 && t < 1.0 && u >= 0.0 && u <= 1.0) {
        return true;
    }
    return false;
}

// function used to see if the cell is occluded by a circular obstacle
bool RiskLocalMap::intersectsCircle(double rx, double ry,
                      double cx, double cy,
                      const obstacle_detector::CircleObstacle &circle)
{
    // circle center
    double ox = circle.center.x;
    double oy = circle.center.y;
    double r  = circle.true_radius;

    // line robot -> cell, param: P(t) = (rx, ry) + t*(dx, dy), t in [0,1]
    double dx = (cx - rx);
    double dy = (cy - ry);


    double Ox = ox - rx;
    double Oy = oy - ry;

    // solve (dx*t - Ox)^2 + (dy*t - Oy)^2 = r^2
    double A = dx*dx + dy*dy;
    double B = -2.0 * (Ox*dx + Oy*dy);
    double C = Ox*Ox + Oy*Oy - r*r;

    double disc = B*B - 4.0*A*C;
    if (disc < 0.0) {
        // no real intersection
        return false;
    }

    double sqrt_disc = std::sqrt(disc);
    double t1 = (-B + sqrt_disc) / (2.0 * A);
    double t2 = (-B - sqrt_disc) / (2.0 * A);

    auto isBetween0and1 = [](double val) {
        return (val > 0.0 && val < 1.0);
    };

    // if at least a solution in (0,1), the line intersecate the circle 
    if (isBetween0and1(t1) || isBetween0and1(t2)) {
        return true;
    }
    return false;
}

double RiskLocalMap::Phi(double z) const
{
    // Standard Gaussian CDF: 0.5 * [1 + erf(z / sqrt(2))]
    return 0.5 * (1.0 + std::erf(z / M_SQRT2));
}


// for rectangular obstacles
double RiskLocalMap::probAbsLeA(double A, double mean, double sigma) const
{
    // Probability that |X - mean| <= A, for X ~ N(mean, sigma^2).
    // => Pr(-A <= X - mean <= A)
    // => Pr(mean - A <= X <= mean + A)
    // => if sigma ~ 0, deterministic check
    if (sigma <= 1e-5)
    {
        return (std::fabs(mean) <= A) ? 1.0 : 0.0;
    }
    double z1 = ( -A - mean ) / sigma; // lower
    double z2 = (  A - mean ) / sigma; // upper
    double val = Phi(z2) - Phi(z1);
    if (val < 0.0) val = 0.0; 
    if (val > 1.0) val = 1.0;
    return val;
}

// for segments
double RiskLocalMap::probabilityCollisionSegment(double cell_x,
                                          double cell_y,
                                          double sigma_rx,
                                          double sigma_ry,
                                          const obstacle_detector::SegmentObstacle &segment,
                                          double robot_r) const
{
    // compute nominal distance (robot = cell_x, cell_y)
    double d_mean = RiskLocalMap::pointSegmentDistance(cell_x, cell_y,
                                         segment.first_point.x, segment.first_point.y,
                                         segment.last_point.x,  segment.last_point.y);

    // approximate variance on te distance  => 
    //    if (rx, ry) ~ N((cell_x,cell_y), diag(sigma_rx^2, sigma_ry^2)),
    //    unidimensional extimate as sigmaD ~ sqrt(sigma_rx^2 + sigma_ry^2)
    double sigma_d = std::sqrt(sigma_rx*sigma_rx + sigma_ry*sigma_ry + segment.var_d);

    // pCollision = P(D <= robot_r)
    //  if Y = D - robot_r, Y ~ N(d_mean - robot_r, sigma_d^2)
    //    => P(Y <= 0) = Phi((robot_r - d_mean)/sigma_d)
    if (sigma_d < 1e-9) {
        // if robot uncertainty ~ 0 => collision if d_mean <= robot_r
        return (d_mean <= robot_r) ? 1.0 : 0.0;
    }
    // if (cell_x > 5 && cell_x < 5.2 && cell_y > 2.0 && cell_y <2.2)
    //     ROS_INFO("sigma_d: %f, d_mean: %f, robot_r: %f", sigma_d, d_mean, robot_r);
    double z = (robot_r - d_mean) / sigma_d;
    double pColl = RiskLocalMap::Phi(z);
    // to avoid approximation errors
    if (pColl < 0.0) pColl = 0.0;
    if (pColl > 1.0) pColl = 1.0;
    return pColl;
}

double RiskLocalMap::probabilityCollisionCircle(double cell_x,
                                         double cell_y,
                                         double sigma_rx,
                                         double sigma_ry,
                                         const obstacle_detector::CircleObstacle &circle,
                                         double robot_r) const
{
    double dx = cell_x - circle.center.x;
    double dy = cell_y - circle.center.y;
    double d_mean = std::sqrt(dx*dx + dy*dy);

    double var_pos_robot = 0.5 * (sigma_rx*sigma_rx + sigma_ry*sigma_ry);
    double var_pos_obs   = 0.5 * (circle.var_x + circle.var_y); // ~ circle.var_x
    double var_d         = var_pos_robot + var_pos_obs;

    double R_mean = robot_r + circle.true_radius;
    double var_R  = circle.var_r;

    // Varianza su (D - R)
    double var_diff = var_d + var_R;
    double sigma_diff = std::sqrt(std::max(0.0, var_diff));

    // 5. Compute Probability
    // Handle deterministic case (zero uncertainty) to avoid division by zero
    if (sigma_diff < 1e-9) {
        return (d_mean <= R_mean) ? 1.0 : 0.0;
    }

    // We want P(Distance <= TotalRadius) which is equivalent to P(Distance - TotalRadius <= 0)
    // Z-score formula: z = (Value - Mean) / Sigma
    // z = (0 - (d_mean - R_mean)) / sigma_diff
    double meanDiff = d_mean - R_mean;
    double z = -meanDiff / sigma_diff;

    // Calculate probability using the Gaussian CDF (Phi)
    double pColl = RiskLocalMap::Phi(z);

    // Clamp result for numerical stability
    if (pColl < 0.0) pColl = 0.0;
    if (pColl > 1.0) pColl = 1.0;

    return pColl;
}

double RiskLocalMap::probabilityInsideArea(double cx, double cy,
                             double sigma_x, double sigma_y,
                             const AreaInfo& area) const
{
    double x_min = area.center_x - area.width  / 2.0;
    double x_max = area.center_x + area.width  / 2.0;
    double y_min = area.center_y - area.height / 2.0;
    double y_max = area.center_y + area.height / 2.0;

    auto inside_det = [&](double x, double y){
        return (x >= x_min && x <= x_max && y >= y_min && y <= y_max) ? 1.0 : 0.0;
    };

    // Se sigma è ~0, trattiamo deterministicamente su quella dimensione
    const double eps = 1e-6;

    double Px, Py;

    if (sigma_x <= eps) {
        Px = (cx >= x_min && cx <= x_max) ? 1.0 : 0.0;
    } else {
        Px = RiskLocalMap::Phi((x_max - cx) / sigma_x) - RiskLocalMap::Phi((x_min - cx) / sigma_x);
    }

    if (sigma_y <= eps) {
        Py = (cy >= y_min && cy <= y_max) ? 1.0 : 0.0;
    } else {
        Py = RiskLocalMap::Phi((y_max - cy) / sigma_y) - RiskLocalMap::Phi((y_min - cy) / sigma_y);
    }

    return Px * Py;
}

// risk area map
std::vector<double> RiskLocalMap::computeAreaMap(double sigma_x, double sigma_y)
{
    // Output map in odom grid coordinates
    const auto W = collision_risk_map_msg.info.width;
    const auto H = collision_risk_map_msg.info.height;
    std::vector<double> area_prob_map(W * H, 0.0);

    if (area_info_list_.empty()) {
        return area_prob_map;
    }

    // 1) Prendo UNA SOLA TF: map <- odom
    geometry_msgs::TransformStamped tfm;
    bool tf_ok = true;

    try {
        tfm = tf_->lookupTransform(
            map.header.frame_id,   // target: "map" (o frame della global costmap)
            fixed_frame_,          // source: "darko/odom"
            ros::Time(0),
            transform_timeout_);
    } catch (const tf2::TransformException& ex) {
        tf_ok = false;
        // ROS_WARN_THROTTLE(1.0, "TF odom->map failed in computeAreaMap: %s", ex.what());
    }

    // Converto in tf2::Transform per applicarlo velocemente
    tf2::Transform T_map_odom;
    if (tf_ok) {
        tf2::fromMsg(tfm.transform, T_map_odom);
    }

    const double res = collision_risk_map_msg.info.resolution;
    const double ox  = collision_risk_map_msg.info.origin.position.x;
    const double oy  = collision_risk_map_msg.info.origin.position.y;

    // 2) Per ogni cella: prendo il centro in ODOM, lo porto in MAP, e valuto le aree in MAP
    for (unsigned int iy = 0; iy < H; ++iy) {
        for (unsigned int ix = 0; ix < W; ++ix) {

            // Centro cella in ODOM (fixed_frame_)
            const double cx_odom = ox + (ix + 0.5) * res;
            const double cy_odom = oy + (iy + 0.5) * res;

            double cx_map = cx_odom;
            double cy_map = cy_odom;

            if (tf_ok) {
                tf2::Vector3 p_odom(cx_odom, cy_odom, 0.0);
                tf2::Vector3 p_map  = T_map_odom * p_odom;
                cx_map = p_map.x();
                cy_map = p_map.y();
            }

            double pNoArea = 1.0;

            for (const auto& area : area_info_list_) {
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





std::vector<double> RiskLocalMap::computeCollisionMap(double robot_r,
                                                      double sigma_rx, double sigma_ry,
                                                      std::vector<uint8_t>& visible_mask,
                                                      std::vector<double>& moving_map_out)
{
    const int W = collision_risk_map_msg.info.width;
    const int H = collision_risk_map_msg.info.height;

    const int center_x = W / 2;
    const int center_y = H / 2;

    const double res = collision_risk_map_msg.info.resolution;
    const double ox  = collision_risk_map_msg.info.origin.position.x;
    const double oy  = collision_risk_map_msg.info.origin.position.y;

    // robot coordinates (center cell)
    const double rx = ox + (center_x + 0.5) * res;
    const double ry = oy + (center_y + 0.5) * res;

    std::vector<double> collision_map(W * H, 0.0);
    moving_map_out.assign(W * H, 0.0);
    visible_mask.assign(W * H, 1);

    // DEBUG: print sigmas once per second
    static double last_print_time = 0.0;
    if (ros::Time::now().toSec() - last_print_time > 1.0) {
        last_print_time = ros::Time::now().toSec();
        std::stringstream ss;
        
        // Robot actuation sigma (using same logic as circle check)
        const double var_pos_robot = sigma_rx*sigma_rx + sigma_ry*sigma_ry;
        const double sigma_act = std::sqrt(var_pos_robot);

        ss << "Sigmas [Actuation=" << sigma_act << "] | Circles (n=" << all_obstacles.circles.size() << "): ";
        
        for (const auto &c : all_obstacles.circles) {
             // Obstacle detection sigma (using same logic as circle check)
             const double var_pos_obs = std::max(c.var_x, c.var_y);
             const double sigma_det = std::sqrt(var_pos_obs + c.var_r);
             
             // Total position sigma
             const double sigma_tot_pos = std::sqrt(var_pos_robot);
             
             // Total combined sigma including radius uncertainty (sigma_diff used in collision prob)
             const double sigma_diff = std::sqrt(var_pos_robot + var_pos_obs + c.var_r);

             ss << "[Det=" << sigma_det 
                << " PosTot=" << sigma_tot_pos 
                << " SigDiff=" << sigma_diff 
                << "] ";
        }
        // ROS_INFO_STREAM(ss.str());
    }

    // --- small helpers (fast, same math as your functions) ---
    auto clamp01 = [](double p){
        if (p < 0.0) return 0.0;
        if (p > 1.0) return 1.0;
        return p;
    };

    // segment: p = Phi((r - d_mean)/sigma_d)
    auto pSeg = [&](double d_mean, double sigma_d, double r)->double {
        if (sigma_d < 1e-9) return (d_mean <= r) ? 1.0 : 0.0;
        const double z = (r - d_mean) / sigma_d;
        return clamp01(RiskLocalMap::Phi(z));
    };

    // circle: same as probabilityCollisionCircle, but reuse sigma_diff
    // p = Phi( (R_mean - d_mean) / sigma_diff )
    auto pCircFromSigma = [&](double d_mean, double sigma_diff, double R_mean)->double {
        if (sigma_diff < 1e-9) return (d_mean <= R_mean) ? 1.0 : 0.0;
        const double z = (R_mean - d_mean) / sigma_diff;
        return clamp01(RiskLocalMap::Phi(z));
    };

    // gating threshold
    constexpr double p_lo = 0.002;        // 0.2%
    constexpr double z_lo = -2.88;        // Phi^{-1}(0.002)
    constexpr double p_hi = 0.10;
    constexpr double z_hi = -1.281552;

    const double rmax = 0.63;            // raggio "allargato" (tunable)

    
    // segment/circle Phi use
    auto PhiLocal = [&](double z)->double {
    return RiskLocalMap::Phi(z);
    };

    // gating: "con questo sigma e questo d_mean, rmax può arrivare almeno a p_lo?"
    auto canReachAtLeast = [&](double threshold_p, double R_minus_d_over_sigma)->bool {
        if (threshold_p == p_lo) return (R_minus_d_over_sigma >= z_lo);
        if (threshold_p == p_hi) return (R_minus_d_over_sigma >= z_hi);
        return true; 
    };

    // Per-cell sigma: use actual distance to cell instead of fixed lookahead
    // For cells closer than act_L_, angular error is smaller (d * sigma_w instead of L * sigma_w)
    // For cells closer in time than act_tau_, translational error is smaller too
    const double sv = raw_sigma_v_;
    const double sw = raw_sigma_w_;
    const double bv = raw_bias_v_;
    const double bw = raw_bias_w_;
    const double v_robot = std::max(0.1, robot_linear_vel_);  // floor to avoid division by zero
    const double L_max  = act_L_;
    const double tau_max = act_tau_;
    const double kappa = std::max(0.0, std::min(1.0, act_bias_weight_));

    // ---- main loop ----
    for (int iy = 0; iy < H; ++iy)
    {
        const double cy = oy + (iy + 0.5) * res;

        for (int ix = 0; ix < W; ++ix)
        {
            const double cx = ox + (ix + 0.5) * res;
            const double dx_cell = cx - rx;
            const double dy_cell = cy - ry;
            const double distCell = std::max(std::fabs(dx_cell), std::fabs(dy_cell));

            // Per-cell actuation sigma: scale with actual distance
            const double d_cell = std::sqrt(dx_cell*dx_cell + dy_cell*dy_cell);
            const double d_eff = std::min(d_cell, L_max);
            const double tau_eff = std::min(d_cell / v_robot, tau_max);
            const double sig_trans_cell = sv * tau_eff;
            const double sig_ang_cell   = d_eff * sw;
            double sig_lat_cell = std::sqrt(sig_trans_cell*sig_trans_cell + sig_ang_cell*sig_ang_cell);
            if (act_use_bias_) {
                const double mu_lat_cell = std::fabs(tau_eff * bv + d_eff * bw);
                sig_lat_cell = std::sqrt(sig_lat_cell*sig_lat_cell + (kappa*mu_lat_cell)*(kappa*mu_lat_cell));
            }
            sig_lat_cell = std::max(sig_lat_cell, 1e-4);

            // Use per-cell sigma instead of uniform sigma_rx/sigma_ry
            const double sigma_rx_cell = sig_lat_cell;
            const double sigma_ry_cell = sig_lat_cell;

            // =======================
            // 1) PASS NOMINALE
            // =======================
            double pNoCollisionStatic = 1.0;
            double pNoCollisionMoving = 1.0;

            // segments (All static)
            for (const auto &seg : all_obstacles.segments)
            {
                const double d_mean = RiskLocalMap::pointSegmentDistance(
                    cx, cy,
                    seg.first_point.x, seg.first_point.y,
                    seg.last_point.x,  seg.last_point.y
                );

                // ROS_INFO("Segment: d_mean=%f, var_d=%f", d_mean, seg.var_d);

                const double sigma_d = std::sqrt(sigma_rx_cell*sigma_rx_cell + sigma_ry_cell*sigma_ry_cell + seg.var_d);
                const double p = pSeg(d_mean, sigma_d, robot_r);

                pNoCollisionStatic *= (1.0 - p);
                if (pNoCollisionStatic < 1e-4) { pNoCollisionStatic = 0.0; break; }
            }

            // circles (Mixed static/moving)
            bool staticStillPossible = (pNoCollisionStatic > 0.0);

            for (const auto &circle : all_obstacles.circles)
            {
                const float vx  = circle.velocity.x;
                const float vy  = circle.velocity.y;
                const float vel = std::sqrt(vx*vx + vy*vy);

                if (vel > 0.2f)
                {
                    // MOVING
                    double pColl_max = 0.0;
                    const double starting_cov_x = circle.var_x;
                    const double starting_cov_y = circle.var_y;

                    const double ds = 0.4;
                    const double dt = ds / vel;
                    const int N = static_cast<int>(std::floor(3.5 / dt));
                    const double v_max_robot = 1.0;

                    for (int k = 0; k <= N; ++k)
                    {
                        const double t = k * dt;
                        if (t > 3.5) break;

                        const double ocx = circle.center.x + vx * t;
                        const double ocy = circle.center.y + vy * t;

                        const double var_x_pred = starting_cov_x + t * t * circle.var_vx;
                        const double var_y_pred = starting_cov_y + t * t * circle.var_vy;

                        const double var_pos_robot = sigma_rx_cell*sigma_rx_cell + sigma_ry_cell*sigma_ry_cell;
                        const double var_pos_obs   = std::max(var_x_pred, var_y_pred);
                        const double var_pos_total = var_pos_robot + var_pos_obs;
                        const double sigma_diff    = std::sqrt(var_pos_total + circle.var_r);

                        const double dxo = cx - ocx;
                        const double dyo = cy - ocy;
                        const double d_mean = std::sqrt(dxo*dxo + dyo*dyo);
                        const double t_react = 1.0; // reactive time
                        const double r_vel_safe = std::max(0.0, vel * (t_react - t)); // safety margin based on velocity
                        const double R_mean = robot_r + circle.true_radius + r_vel_safe;

                        double p_t = pCircFromSigma(d_mean, sigma_diff, R_mean);

                        // Reachability weighting: if the predicted obstacle position
                        // is farther than v_max_robot * t from the robot, the robot
                        // can't be there yet, so reduce collision probability.
                        const double dist_rob_obs = std::sqrt(
                            (ocx - rx) * (ocx - rx) + (ocy - ry) * (ocy - ry));
                        const double max_reachable = (v_max_robot + vel) * t;
                        if (dist_rob_obs > max_reachable) {
                            p_t *= std::exp(-(dist_rob_obs - max_reachable));
                        }

                        // p_t *= (1.0 - 0.1 * t);

                        if (p_t > pColl_max) pColl_max = p_t;
                    }

                    pNoCollisionMoving *= (1.0 - pColl_max);
                }
                else if (staticStillPossible)
                {
                    // STATIC
                    const double var_pos_robot = sigma_rx_cell*sigma_rx_cell + sigma_ry_cell*sigma_ry_cell;
                    const double var_pos_obs   = std::max(circle.var_x, circle.var_y);
                    const double var_pos_total = var_pos_robot + var_pos_obs;
                    const double sigma_diff    = std::sqrt(var_pos_total + circle.var_r);

                    const double dx = cx - circle.center.x;
                    const double dy = cy - circle.center.y;
                    const double d_mean = std::sqrt(dx*dx + dy*dy);

                    // ROS_INFO("Circle: d_mean=%f, var_pos_robot=%f, var_pos_obs=%f, sigma_diff=%f", d_mean, var_pos_robot, var_pos_obs, sigma_diff);

                    const double R_mean = robot_r + circle.true_radius;
                    double p = pCircFromSigma(d_mean, sigma_diff, R_mean);

                    pNoCollisionStatic *= (1.0 - p);
                    if (pNoCollisionStatic < 1e-4) { pNoCollisionStatic = 0.0; staticStillPossible = false; }
                }
            }

            double pStatic = 1.0 - pNoCollisionStatic;
            double pMoving = 1.0 - pNoCollisionMoving;
            double sc_r_max = 0.15; // scaling factor for Rmax contribution (tunable)

            // =======================
            // 2) PASS TILT (RMAX) - STATIC
            // =======================
            if (pStatic < p_hi)
            {
                double pNoCollStaticRmax = 1.0;
                
                // Segments Rmax
                for (const auto &seg : all_obstacles.segments)
                {
                    const double d_mean = RiskLocalMap::pointSegmentDistance(
                        cx, cy,
                        seg.first_point.x, seg.first_point.y,
                        seg.last_point.x,  seg.last_point.y
                    );
                    const double sigma_d = std::sqrt(sigma_rx_cell*sigma_rx_cell + sigma_ry_cell*sigma_ry_cell + seg.var_d);

                    if (sigma_d >= 1e-9) {
                        const double z_rmax = (rmax - d_mean) / sigma_d;
                        if (!canReachAtLeast(p_lo, z_rmax)) continue;
                    }

                    const double p_rmax = pSeg(d_mean, sigma_d, rmax) * sc_r_max;
                    pNoCollStaticRmax *= (1.0 - p_rmax);
                    if (1.0 - pNoCollStaticRmax >= p_hi) break;
                }

                // Circles Rmax (Static only)
                if (1.0 - pNoCollStaticRmax < p_hi)
                {
                     for (const auto &circle : all_obstacles.circles)
                     {
                        const float vx  = circle.velocity.x;
                        const float vy  = circle.velocity.y;
                        const float vel = std::sqrt(vx*vx + vy*vy);
                        if (vel > 0.2f) continue; // Skip moving

                        const double var_pos_robot = sigma_rx_cell*sigma_rx_cell + sigma_ry_cell*sigma_ry_cell;
                        const double var_pos_obs   = std::max(circle.var_x, circle.var_y);
                        const double sigma_diff    = std::sqrt(var_pos_robot + var_pos_obs + circle.var_r);

                        const double dxo = cx - circle.center.x;
                        const double dyo = cy - circle.center.y;
                        const double d_mean = std::sqrt(dxo*dxo + dyo*dyo);

                        const double R_mean_rmax = rmax + circle.true_radius;
                        double pColl_max_rmax = 0.0;

                        if (sigma_diff >= 1e-9) {
                            const double z_rmax = (R_mean_rmax - d_mean) / sigma_diff;
                            if (canReachAtLeast(p_lo, z_rmax)) {
                                pColl_max_rmax = pCircFromSigma(d_mean, sigma_diff, R_mean_rmax) * sc_r_max;
                            }
                        } else {
                            if (d_mean <= R_mean_rmax) pColl_max_rmax = 1.0;
                        }

                        if (pColl_max_rmax > 0.0) pNoCollStaticRmax *= (1.0 - pColl_max_rmax);
                        if (1.0 - pNoCollStaticRmax >= p_hi) break;
                     }
                }

                double pStaticRmax = 1.0 - pNoCollStaticRmax;
                if (pStaticRmax > pStatic) {
                    pStatic = std::min(p_hi, pStaticRmax);
                }
            }

            // =======================
            // 3) PASS TILT (RMAX) - MOVING
            // =======================
            if (pMoving < p_hi)
            {
                double pNoCollMovingRmax = 1.0;

                for (const auto &circle : all_obstacles.circles)
                {
                    const float vx  = circle.velocity.x;
                    const float vy  = circle.velocity.y;
                    const float vel = std::sqrt(vx*vx + vy*vy);
                    if (vel <= 0.2f) continue; // Skip static

                    double pColl_max_rmax = 0.0;
                    const double starting_cov_x = circle.var_x;
                    const double starting_cov_y = circle.var_y;
                    const double ds = 0.4;
                    const double dt = ds / vel;
                    const int N = static_cast<int>(std::floor(3.5 / dt));

                    for (int k = 0; k <= N; ++k)
                    {
                        const double t = k * dt;
                        if (t > 3.5) break;

                        const double ocx = circle.center.x + vx * t;
                        const double ocy = circle.center.y + vy * t;
                        const double var_x_pred = starting_cov_x + t * t * circle.var_vx;
                        const double var_y_pred = starting_cov_y + t * t * circle.var_vy;

                        const double var_pos_robot = sigma_rx_cell*sigma_rx_cell + sigma_ry_cell*sigma_ry_cell;
                        const double var_pos_obs   = std::max(var_x_pred, var_y_pred);
                        const double sigma_diff    = std::sqrt(var_pos_robot + var_pos_obs + circle.var_r);

                        const double dxo = cx - ocx;
                        const double dyo = cy - ocy;
                        const double d_mean = std::sqrt(dxo*dxo + dyo*dyo);
                        const double R_mean_rmax = rmax + circle.true_radius;

                        if (sigma_diff >= 1e-9) {
                            const double z_rmax = (R_mean_rmax - d_mean) / sigma_diff;
                            if (!canReachAtLeast(p_lo, z_rmax)) continue;
                        }

                        double p_t_rmax = pCircFromSigma(d_mean, sigma_diff, R_mean_rmax) * sc_r_max;

                        // Reachability weighting (same as nominal pass)
                        const double dist_rob_obs_rmax = std::sqrt(
                            (ocx - rx) * (ocx - rx) + (ocy - ry) * (ocy - ry));
                        const double v_max_robot = 1.0;
                        const double max_reachable_rmax = (v_max_robot + vel) * t;
                        if (dist_rob_obs_rmax > max_reachable_rmax) {
                            p_t_rmax *= std::exp(-(dist_rob_obs_rmax - max_reachable_rmax));
                        }

                        if (p_t_rmax > pColl_max_rmax) pColl_max_rmax = p_t_rmax;
                    }

                    if (pColl_max_rmax > 0.0) pNoCollMovingRmax *= (1.0 - pColl_max_rmax);
                    if (1.0 - pNoCollMovingRmax >= p_hi) break;
                }

                double pMovingRmax = 1.0 - pNoCollMovingRmax;
                if (pMovingRmax > pMoving) {
                    pMoving = std::min(p_hi, pMovingRmax);
                }
            }


            // VISIBILITY CHECK
            if (distCell > 0.3)
            {
                bool occluded = false;
                for (auto &seg : all_obstacles.segments) {
                    if (intersectsSegment(rx, ry, cx, cy, seg)) { occluded = true; break; }
                }
                if (!occluded) {
                    for (auto &circle : all_obstacles.circles) {
                        // Gli ostacoli dinamici NON generano occlusione: la loro
                        // "ombra" e' effimera (si spostano) e non deve congelare la
                        // memoria della mappa dietro di loro. Solo i cerchi ~fermi occludono.
                        const float vx = circle.velocity.x;
                        const float vy = circle.velocity.y;
                        if (std::sqrt(vx * vx + vy * vy) > 0.2f) continue; // skip ostacoli in movimento
                        if (intersectsCircle(rx, ry, cx, cy, circle)) { occluded = true; break; }
                    }
                }
                if (occluded) {
                    visible_mask[ix + iy*W] = 0;
                }
            }

            collision_map[ix + iy * W] = pStatic;
            moving_map_out[ix + iy * W] = pMoving;
        }
    }

    return collision_map;
}

static void buildNearOcclusionMask(
    int W, int H,
    const std::vector<uint8_t>& occluded,
    double res,
    double r_occ_m,
    std::vector<uint8_t>& near_occ)
{
    near_occ.assign(W * H, 0);
    if (occluded.empty()) return;

    const int R = std::max(0, (int)std::ceil(r_occ_m / res));
    if (R == 0) return;

    std::queue<int> q;
    std::vector<int> dist(W * H, -1);

    // multi-source: tutte le celle occluse partono da distanza 0
    for (int i = 0; i < W * H; ++i) {
        if (occluded[i]) {
            dist[i] = 0;
            q.push(i);
            near_occ[i] = 1; // anche la cella occlusa è dentro il buffer
        }
    }

    // 4-neighborhood (puoi fare 8 se vuoi più “tondo”)
    const int dx[4] = {1, -1, 0, 0};
    const int dy[4] = {0, 0, 1, -1};

    while (!q.empty()) {
        const int cur = q.front(); q.pop();
        const int cd = dist[cur];
        if (cd >= R) continue;

        const int cx = cur % W;
        const int cy = cur / W;

        for (int k = 0; k < 4; ++k) {
            const int nx = cx + dx[k];
            const int ny = cy + dy[k];
            if (nx < 0 || nx >= W || ny < 0 || ny >= H) continue;

            const int ni = nx + ny * W;
            if (dist[ni] != -1) continue;

            dist[ni] = cd + 1;
            near_occ[ni] = 1;
            q.push(ni);
        }
    }
}


bool RiskLocalMap::isValidLocal(int i_x, int i_y, int index)
{
    if ((i_y >= 0) && (i_y < collision_risk_map_msg.info.height) && (i_x >= 0)  && (i_x < collision_risk_map_msg.info.width) &&  index >= 0 && (index < (collision_risk_map_msg.data.size())) ) return true;
    return false;
}

bool RiskLocalMap::isFreeInGlobalCostmap(double wx, double wy, int threshold) const
{
    if (!map_received) return false;

    geometry_msgs::PointStamped p_in, p_out;
    p_in.header.stamp = ros::Time(0);
    p_in.header.frame_id = "darko/odom";   // ASSUNZIONE: input sempre in odom
    p_in.point.x = wx;
    p_in.point.y = wy;
    p_in.point.z = 0.0;

    try {
        auto tfm = tf_->lookupTransform(map.header.frame_id,
                                        "darko/odom",
                                        ros::Time(0),
                                        transform_timeout_);
        tf2::doTransform(p_in, p_out, tfm);
    }
    catch (const tf2::TransformException& ex) {
        // ROS_WARN_THROTTLE(1.0,
        //     "TF odom->map failed in isFreeInGlobalCostmap: %s", ex.what());
        return false; // conservativo
    }

    int gx = static_cast<int>((p_out.point.x - origin_x) / resolution);
    int gy = static_cast<int>((p_out.point.y - origin_y) / resolution);

    if (gx < 0 || gx >= static_cast<int>(w) ||
        gy < 0 || gy >= static_cast<int>(h))
        return false;

    int idx = gx + gy * w;
    int8_t cost = map.data[idx];

    // celle libere o quasi libere
    return (cost >= 0 && cost < threshold);
}



double RiskLocalMap::pointSegmentDistance(double x0, double y0, double x1, double y1, double x2, double y2) const
{
    // Compute t for ortogonal projection
    double dx = x2 - x1;
    double dy = y2 - y1;
    double lengthSquared = dx * dx + dy * dy;

    if (lengthSquared == 0.0) {
        // segment is a point
        return std::sqrt((x0 - x1) * (x0 - x1) + (y0 - y1) * (y0 - y1));
    }

    // projection of point P on line AB
    double t = ((x0 - x1) * dx + (y0 - y1) * dy) / lengthSquared;

    // Sif point projected outside segment take closest extreme segment point
    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;

    // projected point coordinates
    double xProj = x1 + t * dx;
    double yProj = y1 + t * dy;

    // compute distance
    return std::sqrt((x0 - xProj) * (x0 - xProj) + (y0 - yProj) * (y0 - yProj));
}


void RiskLocalMap::BuildMap()
{
    InitLocalMaps();
    ros::Rate rate(10.0);
    ros::Time last_time = ros::Time::now();
	while (ros::ok())
    {
        ros::Time current_time = ros::Time::now();
        double elapsed_time = (current_time - last_time).toSec(); // Time between two iterations
        last_time = current_time;

        double expected_time = 1.1 / 10.0; 

        if (elapsed_time > expected_time ) { 
            // ROS_WARN("Loop running too slow! Expected: %.3f s, Actual: %.3f s", expected_time, elapsed_time);
        }
        // ROS_INFO("map_received: %d, pose_received: %d, obstacles_received: %d, processing: %d", map_received, pose_received, obstacles_received, processing);
		if (map_received && pose_received && obstacles_received && localization_map_received && !processing)

        {
            // ROS_INFO("qui");
            processing = true;

            //Initialisation of the local maps
            // GenerateEmptyLocalMaps();
            //Compute occupancy map of lidar measurements
            // ComputeLidarMap();
            // InflateLidarObstacles(l_robot/2+3*max(sqrt(robot_pose.pose.covariance[0]), sqrt(robot_pose.pose.covariance[7])));
            
            UpdateMapOrigins();
            //Compute the local localisation risk map based on ORU map
            ComputeLocalizationRiskMap(); //OK now it is the weighted risk map, not only localization
            //GenerateObstacleUncertaintyMap(); //debug
            const double sigma_act = sigmaX_0;   // actuation/propagation (già aggiornato in PoseCallback)
            // const double sigma_act_y = sigmaY_0;

            const double sigma_loc = std::max(sigma_amcl_x_, sigma_amcl_y_); // localization (prendo il peggiore tra x e y, per essere conservativo)
            // const double sigma_loc_y = sigma_amcl_y_;

            // Somma in quadratura (assumendo indipendenza)
            const double sigma_tot = std::sqrt(sigma_act*sigma_act + sigma_loc*sigma_loc);

            // const double sigma_tot_y = std::sqrt(sigma_act_y*sigma_act_y + sigma_loc_y*sigma_loc_y);

            auto area_prob_map = computeAreaMap(sigma_tot, sigma_tot);
            
   
            // auto collision_map = computeCollisionMap(l_robot/2, sigmaX_0, sigmaY_0);
            std::vector<uint8_t> visible;
            std::vector<double> moving_vec;
            auto collision_map = computeCollisionMap(l_robot/2, sigmaX_0, sigmaY_0, visible, moving_vec);

            // --- robot pose now (odom) ---
            // const double rx = robot_pose.pose.pose.position.x;
            // const double ry = robot_pose.pose.pose.position.y;

            // // init prev pose (first iteration)
            // if (!prev_robot_init_) {
            //     prev_rx_ = rx;
            //     prev_ry_ = ry;
            //     prev_robot_init_ = true;
            // }

            const int W = (int)collision_risk_map_msg.info.width;
            const int H = (int)collision_risk_map_msg.info.height;

            const double res = collision_risk_map_msg.info.resolution;
            const double ox  = collision_risk_map_msg.info.origin.position.x;
            const double oy  = collision_risk_map_msg.info.origin.position.y;

            // --- robot pose now (odom) ---
            const double rx = robot_pose.pose.pose.position.x;
            const double ry = robot_pose.pose.pose.position.y;

            // --- masks: occluded + near_occ ---
            std::vector<uint8_t> occluded(W * H, 0);
            occluded.assign(W * H, 0);

            // visible è 1 = visibile, 0 = occluso
            for (int i = 0; i < W * H; ++i) {
                // se visible è vuoto per qualche motivo, considera tutto visibile
                const bool is_occ = (!visible.empty() && !visible[i]);
                occluded[i] = is_occ ? 1 : 0;
            }

            // buffer attorno alle occlusioni: raggio in metri (tunable)
            const double r_occ_m = 0.7; // es: 0.6m (scegli tu)
            std::vector<uint8_t> near_occ;
            //buildNearOcclusionMask(W, H, occluded, res, r_occ_m, near_occ);
            buildNearOccludedMaskBFS_Directional(W, H, occluded, (int)(r_occ_m / res), W/2, H/2, near_occ);

            // --- near robot threshold (vince su occlusione/buffer) ---
            // const double r_near_m  = 0.8;     // sotto questa distanza fidati SEMPRE del nuovo
            // const double r_near_m2 = r_near_m * r_near_m;

            // helper: distanza robot-cella (in odom/world)
            // auto dist2_robot_cell = [&](int x, int y) -> double {
            //     const double wx = ox + (x + 0.5) * res;
            //     const double wy = oy + (y + 0.5) * res;
            //     const double dx = wx - rx;
            //     const double dy = wy - ry;
            //     return dx*dx + dy*dy;
            // };

            // --- update loop ---
            for (int y = 0; y < H; ++y) {
                for (int x = 0; x < W; ++x) {
                    const int i = x + y * W;

                    const int8_t old_val = collision_risk_map_msg.data[i];
                    
                    double p = collision_map[i];
                    int val = (int)std::lround(p * 100.0);
                    if (p > 0.01 && val == 0) {
                        val = 1;
                    }
                    const int8_t new_val = (int8_t)val;

                    // 0) se cella nuova (senza memoria) -> scrivi
                    if (old_val < 0) {
                        collision_risk_map_msg.data[i] = std::max<int8_t>(kCollisionUnobservedPrior, new_val);
                        continue;
                    }

                    // distanza dal robot
                    // const double d2 = dist2_robot_cell(x, y);
                    // const bool near_robot = (d2 <= 1.0);

                    // 1) se sono molto vicino al robot -> usa nuovo SEMPRE (anche se occlusa/buffer)
                    // if (near_robot) {
                    //     collision_risk_map_msg.data[i] = new_val;
                    //     continue;
                    // }

                    // 2) cella occlusa -> mantieni memoria pura (non update)
                    if (occluded[i] || near_occ[i]) {
                        collision_risk_map_msg.data[i] = std::max(old_val, new_val);
                        continue;
                    }

                    // 3) cella nel buffer vicino a occlusione -> non farla scendere
                    // if (!near_occ.empty() && near_occ[i]) {
                    //     collision_risk_map_msg.data[i] = std::max(old_val, new_val);
                    //     continue;
                    // }

                    // 4) altrove -> aggiorna normalmente
                    collision_risk_map_msg.data[i] = new_val;
                }
            }


            // update prev robot pose at end of iteration
            // prev_rx_ = rx;
            // prev_ry_ = ry;


            //float sigma_robot=std::max(std::sqrt(robot_pose.pose.covariance[0]), std::sqrt(robot_pose.pose.covariance[7]));
            //ComputeLidarMapWithInflation(l_robot/2,sigma_0);
            
            // std::cout << "l robot: " << l_robot/2 << std::endl;
            // std::cout << "Sigma robot: " << sigmaX_0 << sigmaY_0 << std::endl; 

            

        // for (size_t i=0; i<collision_map.size();i++){
        // collision_risk_map_msg.data[i] = static_cast<int8_t>(round(collision_map[i] *100));}


        collision_risk_map_msg.header.frame_id =  fixed_frame_;
		collision_risk_map_msg.header.stamp = ros::Time::now();
        collision_risk_map_pub_.publish(collision_risk_map_msg );

        
        localization_risk_map_msg.header.frame_id =  fixed_frame_;
		localization_risk_map_msg.header.stamp = ros::Time::now();
        localization_risk_map_pub_.publish(localization_risk_map_msg);

		processing = false;

        const size_t expected = area_risk_map_msg.info.width * area_risk_map_msg.info.height;

        // riempi data
        area_risk_map_msg.data.resize(expected);
        for (size_t i = 0; i < expected; ++i) {
        double p = (i < area_prob_map.size()) ? area_prob_map[i] : 0.0;
        area_risk_map_msg.data[i] = static_cast<int8_t>(std::round(p * 100.0));
        }

        // header coerente con le altre mappe (stesso ciclo!)
        area_risk_map_msg.header.frame_id = fixed_frame_;
        area_risk_map_msg.header.stamp = ros::Time::now();

        risk_area_2_pub_.publish(area_risk_map_msg);

        // Update and publish moving map
        const size_t expected_moving = moving_map_msg.info.width * moving_map_msg.info.height;
        moving_map_msg.data.resize(expected_moving);
        for (size_t i = 0; i < expected_moving; ++i) {
            double p = (i < moving_vec.size()) ? moving_vec[i] : 0.0;
            int val = (int)std::lround(p * 100.0);
            if (p > 0.01 && val == 0) {
                val = 1;
            }
            moving_map_msg.data[i] = static_cast<int8_t>(val);
        }
        moving_map_msg.header.frame_id = fixed_frame_;
        moving_map_msg.header.stamp = ros::Time::now();
        moving_map_pub_.publish(moving_map_msg);
        }
		ros::spinOnce();
      	rate.sleep();

    }
		
}	

RiskLocalMap::~RiskLocalMap() {

}
