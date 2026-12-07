#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace outdoor_navigation
{

// Latest snapshot obstacle layer, kept separate from raw lidar ray clearing.
// Clears its own grid immediately when the observation topic goes stale.
// Optimizations (both toggleable via ROS parameters):
// - use_sparse_clear: O(K) clearing of previously marked cells instead of full
//   resetMaps() memset (crucial for large global costmaps with millions of cells).
// - fallback_latest_tf: identity fast path when frames match + fallback to
//   latest TF when exact-stamp lookup trails slightly within observation timeout.
class SnapshotObstacleLayer : public nav2_costmap_2d::CostmapLayer
{
public:
  void onInitialize() override
  {
    auto node = node_.lock();
    declareParameter("enabled", rclcpp::ParameterValue(true));
    declareParameter(
      "topic",
      rclcpp::ParameterValue(std::string("/navigation/traversability/steps")));
    declareParameter("observation_timeout_s", rclcpp::ParameterValue(2.0));
    declareParameter("use_sparse_clear", rclcpp::ParameterValue(true));
    declareParameter("fallback_latest_tf", rclcpp::ParameterValue(true));
    node->get_parameter(name_ + ".enabled", enabled_);
    node->get_parameter(name_ + ".topic", topic_);
    node->get_parameter(name_ + ".observation_timeout_s", observation_timeout_s_);
    node->get_parameter(name_ + ".use_sparse_clear", use_sparse_clear_);
    node->get_parameter(name_ + ".fallback_latest_tf", fallback_latest_tf_);

    default_value_ = nav2_costmap_2d::NO_INFORMATION;
    matchSize();
    marked_indices_.reserve(4096);
    current_ = true;

    sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
      topic_, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(cloud_mutex_);
        cloud_ = std::move(msg);
      });
  }

  void matchSize() override
  {
    nav2_costmap_2d::CostmapLayer::matchSize();
    marked_indices_.clear();
  }

  void updateBounds(
    double robot_x, double robot_y, double /*robot_yaw*/,
    double * min_x, double * min_y, double * max_x, double * max_y) override
  {
    if (!enabled_) {
      return;
    }

    sensor_msgs::msg::PointCloud2::SharedPtr cloud;
    {
      std::lock_guard<std::mutex> lock(cloud_mutex_);
      cloud = cloud_;
    }

    const rclcpp::Time now = clock_->now();
    bool fresh = false;
    if (cloud && !cloud->header.frame_id.empty()) {
      const rclcpp::Time stamp(cloud->header.stamp, clock_->get_clock_type());
      const double age_s = (now - stamp).seconds();
      fresh = (age_s >= -0.5) && (age_s <= observation_timeout_s_);
    }

    bool have_transform = false;
    bool is_identity_tf = false;
    tf2::Transform transform;
    if (fresh) {
      const std::string & global_frame = layered_costmap_->getGlobalFrameID();
      if (global_frame == cloud->header.frame_id) {
        is_identity_tf = true;
        have_transform = true;
      } else {
        try {
          const auto tf_stamped = tf_->lookupTransform(
            global_frame,
            cloud->header.frame_id,
            rclcpp::Time(cloud->header.stamp),
            rclcpp::Duration::from_seconds(0.02));
          tf2::fromMsg(tf_stamped.transform, transform);
          have_transform = true;
        } catch (const tf2::TransformException &) {
          if (fallback_latest_tf_) {
            try {
              const auto tf_stamped = tf_->lookupTransform(
                global_frame,
                cloud->header.frame_id,
                tf2::TimePointZero);
              tf2::fromMsg(tf_stamped.transform, transform);
              have_transform = true;
            } catch (const tf2::TransformException &) {
              have_transform = false;
            }
          }
        }
      }
    }

    std::lock_guard<mutex_t> lock(*getMutex());
    const bool rolling = layered_costmap_->isRolling();
    if (rolling) {
      updateOrigin(robot_x - getSizeInMetersX() / 2.0, robot_y - getSizeInMetersY() / 2.0);
    }

    // Always include the previously marked region so cleared or expired cells
    // vanish from the master costmap on this update cycle.
    if (old_min_x_ <= old_max_x_ && old_min_y_ <= old_max_y_) {
      *min_x = std::min(*min_x, old_min_x_);
      *min_y = std::min(*min_y, old_min_y_);
      *max_x = std::max(*max_x, old_max_x_);
      *max_y = std::max(*max_y, old_max_y_);
    }

    if (!fresh) {
      clearMarked(rolling);
      old_min_x_ = old_min_y_ = std::numeric_limits<double>::max();
      old_max_x_ = old_max_y_ = -std::numeric_limits<double>::max();
      return;
    }

    if (!have_transform) {
      return;
    }

    clearMarked(rolling);
    old_min_x_ = old_min_y_ = std::numeric_limits<double>::max();
    old_max_x_ = old_max_y_ = -std::numeric_limits<double>::max();

    const size_t total_cells = static_cast<size_t>(size_x_) * size_y_;
    sensor_msgs::PointCloud2ConstIterator<float> ix(*cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iy(*cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iz(*cloud, "z");
    for (; ix != ix.end(); ++ix, ++iy, ++iz) {
      const float x = *ix;
      const float y = *iy;
      const float z = *iz;
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }
      double wx = static_cast<double>(x);
      double wy = static_cast<double>(y);
      if (!is_identity_tf) {
        const tf2::Vector3 p = transform * tf2::Vector3(wx, wy, static_cast<double>(z));
        wx = p.x();
        wy = p.y();
      }
      unsigned int mx = 0;
      unsigned int my = 0;
      if (worldToMap(wx, wy, mx, my)) {
        const size_t idx = getIndex(mx, my);
        if (idx < total_cells && costmap_[idx] != nav2_costmap_2d::LETHAL_OBSTACLE) {
          costmap_[idx] = nav2_costmap_2d::LETHAL_OBSTACLE;
          if (use_sparse_clear_ && !rolling) {
            marked_indices_.push_back(idx);
          }
        }
        old_min_x_ = std::min(old_min_x_, wx - resolution_);
        old_min_y_ = std::min(old_min_y_, wy - resolution_);
        old_max_x_ = std::max(old_max_x_, wx + resolution_);
        old_max_y_ = std::max(old_max_y_, wy + resolution_);
      }
    }

    if (old_min_x_ <= old_max_x_ && old_min_y_ <= old_max_y_) {
      *min_x = std::min(*min_x, old_min_x_);
      *min_y = std::min(*min_y, old_min_y_);
      *max_x = std::max(*max_x, old_max_x_);
      *max_y = std::max(*max_y, old_max_y_);
    }
  }

  void updateCosts(
    nav2_costmap_2d::Costmap2D & master, int min_i, int min_j, int max_i, int max_j) override
  {
    if (!enabled_) {
      return;
    }
    updateWithMax(master, min_i, min_j, max_i, max_j);
  }

  void reset() override
  {
    std::lock_guard<mutex_t> lock(*getMutex());
    resetMaps();
    marked_indices_.clear();
    old_min_x_ = old_min_y_ = std::numeric_limits<double>::max();
    old_max_x_ = old_max_y_ = -std::numeric_limits<double>::max();
    current_ = true;
  }

  bool isClearable() override
  {
    return false;
  }

private:
  void clearMarked(bool rolling)
  {
    // On rolling windows (small 200x200 local costmap), updateOrigin shifts indices,
    // so full resetMaps() (~40 KB) is exact and instant. On fixed global costmaps
    // (millions of cells), sparse clearing is O(K) (~1000x faster).
    if (!use_sparse_clear_ || rolling || !costmap_) {
      resetMaps();
      marked_indices_.clear();
      return;
    }
    const size_t total = static_cast<size_t>(size_x_) * size_y_;
    for (const size_t idx : marked_indices_) {
      if (idx < total) {
        costmap_[idx] = default_value_;
      }
    }
    marked_indices_.clear();
  }

  std::string topic_{"/navigation/traversability/steps"};
  double observation_timeout_s_{2.0};
  bool use_sparse_clear_{true};
  bool fallback_latest_tf_{true};

  std::mutex cloud_mutex_;
  sensor_msgs::msg::PointCloud2::SharedPtr cloud_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;

  std::vector<size_t> marked_indices_;
  double old_min_x_{std::numeric_limits<double>::max()};
  double old_min_y_{std::numeric_limits<double>::max()};
  double old_max_x_{-std::numeric_limits<double>::max()};
  double old_max_y_{-std::numeric_limits<double>::max()};
};

}  // namespace outdoor_navigation

PLUGINLIB_EXPORT_CLASS(outdoor_navigation::SnapshotObstacleLayer, nav2_costmap_2d::Layer)
