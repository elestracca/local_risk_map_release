#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <algorithm>
#include <cmath>
#include <string>

nav_msgs::OccupancyGrid risk_map, collision_map, moving_map;
bool risk_received = false, collision_received = false, moving_received = false;

double w_risk = 0.6;
double w_collision = 1.0;
double w_moving = 1.0;
bool unknown_as_zero = true;

static inline int clampInt(int v, int lo, int hi) {
  return std::max(lo, std::min(hi, v));
}

static bool sameGeometry(const nav_msgs::OccupancyGrid& a, const nav_msgs::OccupancyGrid& b) {
  const auto& ia = a.info;
  const auto& ib = b.info;
  return ia.width == ib.width &&
         ia.height == ib.height &&
         std::fabs(ia.resolution - ib.resolution) < 1e-9 &&
         std::fabs(ia.origin.position.x - ib.origin.position.x) < 1e-6 &&
         std::fabs(ia.origin.position.y - ib.origin.position.y) < 1e-6;
}

void RiskCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
  risk_map = *msg;
  risk_received = true;
}

void CollisionCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
  collision_map = *msg;
  collision_received = true;
}

void MovingCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
  moving_map = *msg;
  moving_received = true;
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "merge_mapper");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  std::string risk_topic, collision_topic, moving_topic, out_topic;
  pnh.param<std::string>("risk_topic", risk_topic, std::string("darko/risk_area_2"));
  pnh.param<std::string>("collision_topic", collision_topic, std::string("darko/collision_risk_map"));
  pnh.param<std::string>("moving_topic", moving_topic, std::string("darko/moving_obstacles_map"));
  pnh.param<std::string>("output_topic", out_topic, std::string("darko/local_weighted_map"));

  pnh.param("w_risk", w_risk, 0.6);
  pnh.param("w_collision", w_collision, 1.0);
  pnh.param("w_moving", w_moving, 0.99);
  pnh.param("unknown_as_zero", unknown_as_zero, true);

  ros::Subscriber risk_sub = nh.subscribe(risk_topic, 1, RiskCallback);
  ros::Subscriber collision_sub = nh.subscribe(collision_topic, 1, CollisionCallback);
  ros::Subscriber moving_sub = nh.subscribe(moving_topic, 1, MovingCallback);

  // latch=true così RViz la vede anche se pubblichi “poco”
  ros::Publisher pub = nh.advertise<nav_msgs::OccupancyGrid>(out_topic, 1, true);

  ros::Rate rate(10);

  while (ros::ok()) {
    ros::spinOnce();

    if (!risk_received || !collision_received || !moving_received) {
      rate.sleep();
      continue;
    }

    if (!sameGeometry(risk_map, collision_map) || !sameGeometry(collision_map, moving_map)) {
      // ROS_WARN_THROTTLE(2.0, "[merge_mapper] Geometrie diverse (size/res/origin). "
      //                        "Impossibile fondere cella-a-cella senza ricampionamento.");
      rate.sleep();
      continue;
    }

    // Output con geometria della collision (equivalente alla risk, dato che sono uguali)
    nav_msgs::OccupancyGrid out = collision_map;
    out.header.stamp = ros::Time::now();
    out.data.assign(out.data.size(), -1);

    const size_t n = out.data.size();
    for (size_t i = 0; i < n; ++i) {
      const int c = collision_map.data[i];
      const int r = risk_map.data[i];
      const int m = moving_map.data[i];

      bool c_unknown = (c < 0);
      bool r_unknown = (r < 0);
      bool m_unknown = (m < 0);

      if (!unknown_as_zero) {
        if (c_unknown && r_unknown && m_unknown) {
          out.data[i] = -1;
          continue;
        }
      }

      const double cv = c_unknown ? 0.0 : w_collision * std::max(0, c);
      const double rv = r_unknown ? 0.0 : w_risk * std::max(0, r);
      const double mv = m_unknown ? 0.0 : w_moving * std::max(0, m);

      int v = static_cast<int>(std::lround(std::max({cv, rv, mv})));
      out.data[i] = static_cast<int8_t>(clampInt(v, 0, 100));
    }

    pub.publish(out);
    rate.sleep();
  }

  return 0;
}
