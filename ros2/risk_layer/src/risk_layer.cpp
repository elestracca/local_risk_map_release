#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "nav2_msgs/srv/clear_entire_costmap.hpp"
#include <mutex>
#include <cmath>
#include <vector>
#include <algorithm>

namespace risk_layer
{

class RiskLayer : public nav2_costmap_2d::CostmapLayer
{
public:
  RiskLayer() = default;
  ~RiskLayer() override = default;

  void onInitialize() override
  {
    auto node = node_.lock();
    if (!node) {
      RCLCPP_ERROR(rclcpp::get_logger("RiskLayer"), "Impossibile bloccare il puntatore al nodo!");
      return;
    }

    current_ = true;
    enabled_ = true;

    risk_topic_ = node->declare_parameter("risk_topic", "/darko/local_weighted_map");

    use_lidar_ = node->declare_parameter("use_lidar", false);
    lidar_topic_ = node->declare_parameter("lidar_topic", std::string("/merged_laser/scan"));

    enable_recovery_suppression_ =
      node->declare_parameter("enable_recovery_suppression", true);

    suppress_after_clear_sec_ =
      node->declare_parameter("suppress_after_clear_sec", 5.0);

    clear_service_name_ =
      node->declare_parameter("clear_service_name", std::string("/local_costmap/clear_for_recovery"));

    // Risk sub
    sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
      risk_topic_, rclcpp::SystemDefaultsQoS(),
      std::bind(&RiskLayer::riskMapCallback, this, std::placeholders::_1));

    // LiDAR sub (only if enabled)
    if (use_lidar_) {
      scan_sub_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
        lidar_topic_, rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          latest_scan_points_.clear();
          latest_scan_points_.reserve(msg->ranges.size());

          for (size_t i = 0; i < msg->ranges.size(); ++i) {
            float range = msg->ranges[i];
            if (range > msg->range_min && range < msg->range_max) {
              double angle = msg->angle_min + static_cast<double>(i) * msg->angle_increment;
              latest_scan_points_.push_back({range * std::cos(angle), range * std::sin(angle)});
            }
          }
        });
    } else {
      std::lock_guard<std::mutex> lock(mutex_);
      latest_scan_points_.clear();
    }

    // Clear service: ALWAYS available (BT expects it)
    clear_srv_ = node->create_service<nav2_msgs::srv::ClearEntireCostmap>(
      clear_service_name_,
      [this](const std::shared_ptr<nav2_msgs::srv::ClearEntireCostmap::Request> /*req*/,
            std::shared_ptr<nav2_msgs::srv::ClearEntireCostmap::Response> /*res*/) {
        std::lock_guard<std::mutex> lock(mutex_);

        // Service exists but does nothing if LiDAR disabled or suppression disabled
        if (!use_lidar_ || !enable_recovery_suppression_) {
          RCLCPP_DEBUG(
            rclcpp::get_logger("RiskLayer"),
            "clear_for_recovery received, but LiDAR disabled -> no-op");
          return;
        }

        auto n = node_.lock();
        if (!n) return;

        suppress_lidar_until_ =
          n->now() + rclcpp::Duration::from_seconds(suppress_after_clear_sec_);

        latest_scan_points_.clear();

        RCLCPP_WARN(
          rclcpp::get_logger("RiskLayer"),
          "clear_for_recovery: suppressing LiDAR for %.2f s",
          suppress_after_clear_sec_);
      });

    // Only if you inherited from CostmapLayer (recommended in your mixed-layer setup)
    matchSize();
  }


  void matchSize() override
  {
    nav2_costmap_2d::CostmapLayer::matchSize();
  }

  void updateBounds(double, double, double,
                    double* min_x, double* min_y, double* max_x, double* max_y) override
  {
    if (!enabled_) return;

    *min_x = std::min(*min_x, min_x_);
    *min_y = std::min(*min_y, min_y_);
    *max_x = std::max(*max_x, max_x_);
    *max_y = std::max(*max_y, max_y_);
  }

  void updateCosts(nav2_costmap_2d::Costmap2D& master_grid,
                   int min_i, int min_j, int max_i, int max_j) override
  {
    if (!enabled_) return;

    auto node = node_.lock();
    if (!node) return;

    std::lock_guard<std::mutex> lock(mutex_);

    // Pulisci SOLO la costmap interna del layer nell'area
    resetMap(min_i, min_j, max_i, max_j);

    // 1) Risk map -> scrivi nel layer usando setCost() della base class
    if (has_map_) {
      const unsigned int size_x = master_grid.getSizeInCellsX();
      const unsigned int size_y = master_grid.getSizeInCellsY();

      for (int i = min_i; i < max_i && i < static_cast<int>(size_x); ++i) {
        for (int j = min_j; j < max_j && j < static_cast<int>(size_y); ++j) {
          if (i >= static_cast<int>(map_msg_.info.width) ||
              j >= static_cast<int>(map_msg_.info.height)) {
            continue;
          }

          const int index = j * static_cast<int>(map_msg_.info.width) + i;
          const int8_t raw_value = map_msg_.data[index];
          if (raw_value <= 0) continue;

          unsigned char cost;
          if (raw_value >= 100) {
            cost = 253;
          } else {
            cost = static_cast<unsigned char>(static_cast<float>(raw_value) * 2.53f);
          }

          setCost(i, j, cost);
        }
      }
    }

    // 2) LiDAR -> solo se abilitato
    if (use_lidar_) {

      const bool suppress_lidar =
        (enable_recovery_suppression_ && node->now() < suppress_lidar_until_);

      if (suppress_lidar) {
        latest_scan_points_.clear();
      } else if (!latest_scan_points_.empty()) {

        geometry_msgs::msg::TransformStamped transformStamped;
        try {
          transformStamped = tf_->lookupTransform(
            layered_costmap_->getGlobalFrameID(),
            "darko/base_link",
            tf2::TimePointZero
          );
        } catch (const tf2::TransformException & ex) {
          RCLCPP_WARN_THROTTLE(
            rclcpp::get_logger("RiskLayer"), *node, 5000,
            "Could not get transform from darko/base_link to %s: %s",
            layered_costmap_->getGlobalFrameID().c_str(), ex.what());

          fuseIntoMaster(master_grid, min_i, min_j, max_i, max_j);
          return;
        }

        tf2::Quaternion q(
          transformStamped.transform.rotation.x,
          transformStamped.transform.rotation.y,
          transformStamped.transform.rotation.z,
          transformStamped.transform.rotation.w
        );
        tf2::Matrix3x3 m(q);
        tf2::Vector3 pos(
          transformStamped.transform.translation.x,
          transformStamped.transform.translation.y,
          transformStamped.transform.translation.z
        );

        for (const auto& pt : latest_scan_points_) {
          tf2::Vector3 p_in(pt.first, pt.second, 0.0);
          tf2::Vector3 p_out = m * p_in + pos;

          unsigned int mx, my;
          if (master_grid.worldToMap(p_out.x(), p_out.y(), mx, my)) {
            setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
          }
        }
      }
    }

    // 3) Fondi nel master
    fuseIntoMaster(master_grid, min_i, min_j, max_i, max_j);
  }

  bool isClearable() override { return true; }

  void reset() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    has_map_ = false;
    latest_scan_points_.clear();
    suppress_lidar_until_ = rclcpp::Time(0, 0, RCL_ROS_TIME);

    // reset della costmap interna del layer (API della base class)
    resetMaps();
  }

  void riskMapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    map_msg_ = *msg;
    has_map_ = true;

    const double res = msg->info.resolution;
    min_x_ = msg->info.origin.position.x;
    min_y_ = msg->info.origin.position.y;
    max_x_ = min_x_ + msg->info.width * res;
    max_y_ = min_y_ + msg->info.height * res;
  }

private:
  void fuseIntoMaster(nav2_costmap_2d::Costmap2D& master_grid,
                      int min_i, int min_j, int max_i, int max_j)
  {
    // Se nel tuo setup use_lidar==true implica "sono l'unico layer"
    if (use_lidar_) {
      updateWithOverwrite(master_grid, min_i, min_j, max_i, max_j);
    } else {
      updateWithMax(master_grid, min_i, min_j, max_i, max_j);
    }
  }

private:
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Service<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr clear_srv_;

  std::string risk_topic_;
  bool use_lidar_{false};
  std::string lidar_topic_;
  bool enable_recovery_suppression_{true};
  std::string clear_service_name_;
  double suppress_after_clear_sec_{5.0};

  nav_msgs::msg::OccupancyGrid map_msg_;
  bool has_map_{false};
  double min_x_{0.0}, min_y_{0.0}, max_x_{0.0}, max_y_{0.0};

  std::vector<std::pair<double, double>> latest_scan_points_;
  rclcpp::Time suppress_lidar_until_{0, 0, RCL_ROS_TIME};

  std::mutex mutex_;
};

}  // namespace risk_layer

PLUGINLIB_EXPORT_CLASS(risk_layer::RiskLayer, nav2_costmap_2d::Layer)
