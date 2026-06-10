#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/String.h>
#include <geometry_msgs/TransformStamped.h>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2/LinearMath/Transform.h>

#include <sstream>
#include <string>
#include <vector>
#include <cmath>
#include <algorithm>

struct AreaInfo
{
  std::string label;
  double center_x{0.0};
  double center_y{0.0};
  double width{0.0};
  double height{0.0};
};

class RiskLocalAreaMapNode
{
public:
  RiskLocalAreaMapNode(ros::NodeHandle& nh, ros::NodeHandle& pnh)
  : nh_(nh),
    pnh_(pnh),
    tf_buffer_(ros::Duration(tf_buffer_duration_)),
    tf_listener_(tf_buffer_)
  {
    // Params
    pnh_.param<std::string>("pose_topic", pose_topic_, "/darko/robotnik_base_control/odom");
    pnh_.param<std::string>("area_info_topic", area_info_topic_, "/darko/area_info");
    pnh_.param<std::string>("fixed_frame", fixed_frame_, "darko/odom");
    pnh_.param<std::string>("areas_frame", areas_frame_, "darko/map"); // frame in cui sono definiti center_x/center_y delle aree
    pnh_.param<std::string>("output_topic", output_topic_, "/darko/local_weighted_map");

    pnh_.param("local_map_dim", max_dist_, 3.5);        // half-size (m)
    pnh_.param("local_map_res", local_res_, 0.05);      // resolution (m/cell)
    pnh_.param("publish_rate", publish_rate_, 10.0);    // Hz

    double tmp_timeout = 0.2;
    pnh_.param("transform_timeout", tmp_timeout, 0.2);
    transform_timeout_ = ros::Duration(tmp_timeout);
    pnh_.param("area_risk_weight", area_risk_weight_, 60);


    pnh_.param("tf_buffer_duration", tf_buffer_duration_, 10.0);
    pnh_.param<std::string>("global_map_topic", global_map_topic_, "/darko/move_base/global_costmap/costmap");

    // Subs
    global_map_sub_ = nh_.subscribe(global_map_topic_, 1, &RiskLocalAreaMapNode::globalMapCb, this);

    // Pubs
    localization_risk_pub_ = nh_.advertise<nav_msgs::OccupancyGrid>("/darko/localization_risk_map", 1);

    // Subs
    pose_sub_ = nh_.subscribe(pose_topic_, 50, &RiskLocalAreaMapNode::poseCb, this);
    area_sub_ = nh_.subscribe(area_info_topic_, 50, &RiskLocalAreaMapNode::areaCb, this);

    // Pub
    map_pub_ = nh_.advertise<nav_msgs::OccupancyGrid>(output_topic_, 1, true);

    // Timer
    timer_ = nh_.createTimer(ros::Duration(1.0 / std::max(0.1, publish_rate_)),
                             &RiskLocalAreaMapNode::timerCb, this);

    // ROS_INFO("RiskLocalAreaMapNode ready. Publishing %s", output_topic_.c_str());
  }

private:
  nav_msgs::OccupancyGrid global_map_;
  bool global_map_received_{false};
  ros::Subscriber global_map_sub_;
  ros::Publisher localization_risk_pub_;
  std::string global_map_topic_;
  bool area_info_received_{false};
  int  area_msgs_needed_{2};
  int  area_msgs_count_{0};
  void poseCb(const nav_msgs::Odometry::ConstPtr& msg)
  {
    robot_x_ = msg->pose.pose.position.x;
    robot_y_ = msg->pose.pose.position.y;
    pose_received_ = true;
  }

  void areaCb(const std_msgs::String::ConstPtr& msg)
  {
    if (area_info_received_)
      return;

    AreaInfo area;
    std::istringstream ss(msg->data);
    std::string token;

    std::getline(ss, token, ':');
    area.label = token;

    std::getline(ss, token);

    if (4 != std::sscanf(token.c_str(), " Center=(%lf, %lf), Width=%lf, Height=%lf",
                        &area.center_x, &area.center_y, &area.width, &area.height))
    {
      // ROS_WARN_THROTTLE(2.0, "AreaInfo parse failed: '%s'", msg->data.c_str());
      return;
    }

    areas_.push_back(area);
    area_msgs_count_++;

    // ROS_INFO("Area received (%d/%d): %s Center=(%.2f,%.2f) Size=(%.2fx%.2f)",
    //         area_msgs_count_, area_msgs_needed_, area.label.c_str(),
    //         area.center_x, area.center_y, area.width, area.height);

    // dopo i primi 2 messaggi: stop subscriber
    if (area_msgs_count_ >= area_msgs_needed_) {
      area_info_received_ = true;
      area_sub_.shutdown();
      // ROS_INFO("Received first %d area messages. Shutting down area_info subscriber.",
      //         area_msgs_needed_);
    }
  }

  static inline bool insideRect(double x, double y, const AreaInfo& a)
  {
    const double hx = 0.5 * a.width;
    const double hy = 0.5 * a.height;
    return (x >= a.center_x - hx && x <= a.center_x + hx &&
            y >= a.center_y - hy && y <= a.center_y + hy);
  }

  void timerCb(const ros::TimerEvent&)
  {
    if (!pose_received_)
      return;

    nav_msgs::OccupancyGrid out;
    buildEmptyLocalGrid(out);

    computeAndPublishLocalizationRisk(out);

    // TF: areas_frame_ <- fixed_frame_
    geometry_msgs::TransformStamped tfm;
    bool tf_ok = true;
    try {
      tfm = tf_buffer_.lookupTransform(
        areas_frame_,    // target (where areas are expressed)
        fixed_frame_,    // source (grid frame)
        ros::Time(0),
        transform_timeout_);
    } catch (const tf2::TransformException& ex) {
      tf_ok = false;
      // ROS_WARN_THROTTLE(1.0, "TF %s <- %s failed: %s",
      //                   areas_frame_.c_str(), fixed_frame_.c_str(), ex.what());
    }

    tf2::Transform T_target_source;
    if (tf_ok) {
      tf2::fromMsg(tfm.transform, T_target_source);
    }

    const unsigned int W = out.info.width;
    const unsigned int H = out.info.height;
    const double res = out.info.resolution;
    const double ox = out.info.origin.position.x;
    const double oy = out.info.origin.position.y;

    // Se non hai aree, pubblichi mappa vuota
    if (areas_.empty()) {
      map_pub_.publish(out);
      return;
    }

    for (unsigned int iy = 0; iy < H; ++iy) {
      for (unsigned int ix = 0; ix < W; ++ix) {

        // centro cella in fixed_frame_
        const double cx = ox + (ix + 0.5) * res;
        const double cy = oy + (iy + 0.5) * res;

        // trasformo in areas_frame_ (tipicamente "map")
        double xA = cx;
        double yA = cy;
        if (tf_ok) {
          tf2::Vector3 pS(cx, cy, 0.0);
          tf2::Vector3 pT = T_target_source * pS;
          xA = pT.x();
          yA = pT.y();
        }

        // inside any risk area?
        bool in_any = false;
        for (const auto& a : areas_) {
          if (insideRect(xA, yA, a)) {
            in_any = true;
            break;
          }
        }

        out.data[ix + iy * W] = in_any ? area_risk_weight_ : 0;

      }
    }

    map_pub_.publish(out);
  }

  void buildEmptyLocalGrid(nav_msgs::OccupancyGrid& grid)
  {
    const int side = static_cast<int>(std::ceil(max_dist_ / local_res_));
    const int width = 2 * side;
    const int height = 2 * side;

    grid.header.stamp = ros::Time::now();
    grid.header.frame_id = fixed_frame_;

    grid.info.resolution = local_res_;
    grid.info.width = width;
    grid.info.height = height;

    // origin (bottom-left) such that robot is centered
    grid.info.origin.position.x = robot_x_ - (width * local_res_ / 2.0);
    grid.info.origin.position.y = robot_y_ - (height * local_res_ / 2.0);
    grid.info.origin.orientation.w = 1.0;

    grid.data.assign(width * height, 0);
  }

  void globalMapCb(const nav_msgs::OccupancyGrid::ConstPtr& msg)
{
  global_map_ = *msg;
  global_map_received_ = true;
}

void computeAndPublishLocalizationRisk(const nav_msgs::OccupancyGrid& local_grid_template)
{
  if (!global_map_received_) return;

  nav_msgs::OccupancyGrid loc_risk_map = local_grid_template;
  
  // Parametri griglia locale (in odom)
  float l_ox = loc_risk_map.info.origin.position.x;
  float l_oy = loc_risk_map.info.origin.position.y;
  int l_w = loc_risk_map.info.width;
  int l_h = loc_risk_map.info.height;
  float l_res = loc_risk_map.info.resolution;

  // Parametri mappa globale (in map)
  float g_ox = global_map_.info.origin.position.x;
  float g_oy = global_map_.info.origin.position.y;
  float g_res = global_map_.info.resolution;
  int g_w = global_map_.info.width;

  // TF: areas_frame_ (map) <- fixed_frame_ (odom)
  geometry_msgs::TransformStamped tfm;
  try {
    tfm = tf_buffer_.lookupTransform(areas_frame_, fixed_frame_, ros::Time(0), transform_timeout_);
  } catch (const tf2::TransformException& ex) {
    return; // Salta se la TF non è disponibile
  }

  tf2::Transform T_map_odom;
  tf2::fromMsg(tfm.transform, T_map_odom);

  std::fill(loc_risk_map.data.begin(), loc_risk_map.data.end(), -1);

  for (int i = 0; i < l_w * l_h; i++) {
    int lx = i % l_w;
    int ly = i / l_w;

    // Centro cella in ODOM
    double cx_odom = l_ox + (lx * l_res) + (l_res / 2.0);
    double cy_odom = l_oy + (ly * l_res) + (l_res / 2.0);

    // Trasformo in MAP
    tf2::Vector3 p_odom(cx_odom, cy_odom, 0.0);
    tf2::Vector3 p_map = T_map_odom * p_odom;

    // Coordinate nella mappa globale
    int gx = static_cast<int>((p_map.x() - g_ox) / g_res);
    int gy = static_cast<int>((p_map.y() - g_oy) / g_res);

    if (gx >= 0 && gx < g_w && gy >= 0 && gy < (int)global_map_.info.height) {
      loc_risk_map.data[i] = global_map_.data[gx + gy * g_w];
    }
  }

  localization_risk_pub_.publish(loc_risk_map);
}

private:
  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;

  std::string pose_topic_;
  std::string area_info_topic_;
  std::string fixed_frame_;
  std::string areas_frame_;
  std::string output_topic_;

  double max_dist_{3.5};
  double local_res_{0.05};
  double publish_rate_{10.0};
  int area_risk_weight_{60};


  double tf_buffer_duration_{10.0};
  ros::Duration transform_timeout_{0.2};

  ros::Subscriber pose_sub_;
  ros::Subscriber area_sub_;
  ros::Publisher map_pub_;
  ros::Timer timer_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  std::vector<AreaInfo> areas_;

  bool pose_received_{false};
  double robot_x_{0.0};
  double robot_y_{0.0};
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "risk_local_area_map_node");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  RiskLocalAreaMapNode node(nh, pnh);
  ros::spin();
  return 0;
}

