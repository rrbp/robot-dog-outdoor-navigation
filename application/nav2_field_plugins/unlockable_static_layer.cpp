#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/static_layer.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace outdoor_navigation
{

// Refined static map layer (retaining configured costmap resolution when the
// saved map is coarser) that can temporarily unlock static LETHAL_OBSTACLE
// cells confirmed free by live perception, while strictly preserving
// NO_INFORMATION (unmapped background / river / out-of-bounds).
class UnlockableStaticLayer : public nav2_costmap_2d::StaticLayer
{
public:
  void onInitialize() override
  {
    nav2_costmap_2d::StaticLayer::onInitialize();
    auto node = node_.lock();
    node->get_parameter("resolution", resolution_target_);

    declareParameter(
      "confirmed_free_topic",
      rclcpp::ParameterValue(std::string("/navigation/traversability/confirmed_free")));
    declareParameter("unlock_ttl_s", rclcpp::ParameterValue(15.0));
    declareParameter("fallback_latest_tf", rclcpp::ParameterValue(true));
    node->get_parameter(name_ + ".confirmed_free_topic", confirmed_free_topic_);
    node->get_parameter(name_ + ".unlock_ttl_s", unlock_ttl_s_);
    node->get_parameter(name_ + ".fallback_latest_tf", fallback_latest_tf_);

    confirmed_free_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
      confirmed_free_topic_, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(cloud_mutex_);
        cloud_ = std::move(msg);
      });

    map_sub_.reset();
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1));
    if (map_subscribe_transient_local_) {
      qos.transient_local().reliable();
    }
    map_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
      map_topic_, qos,
      [this](nav_msgs::msg::OccupancyGrid::SharedPtr original) {
        refine(original);
      });

    if (subscribe_to_updates_) {
      map_update_sub_.reset();
      map_update_sub_ = node->create_subscription<map_msgs::msg::OccupancyGridUpdate>(
        map_topic_ + "_updates", rclcpp::QoS(10),
        [this](map_msgs::msg::OccupancyGridUpdate::ConstSharedPtr update) {
          if (!source_map_) {
            return;
          }
          if (update->x + update->width > source_map_->info.width ||
            update->y + update->height > source_map_->info.height ||
            update->data.size() != update->width * update->height)
          {
            throw std::invalid_argument("Static update dimensions exceed the source map");
          }
          auto source = std::make_shared<nav_msgs::msg::OccupancyGrid>(*source_map_);
          for (unsigned y = 0; y < update->height; ++y) {
            for (unsigned x = 0; x < update->width; ++x) {
              source->data[(update->y + y) * source->info.width + update->x + x] =
                update->data[y * update->width + x];
            }
          }
          source->header.stamp = update->header.stamp;
          refine(source);
        });
    }
  }

  void reset() override
  {
    {
      std::lock_guard<mutex_t> lock(*getMutex());
      const size_t total = static_cast<size_t>(size_x_) * size_y_;
      if (costmap_ && base_costs_.size() == total) {
        std::copy(base_costs_.begin(), base_costs_.end(), costmap_);
      }
      unlocked_until_.assign(base_costs_.size(), -1.0);
      active_unlocked_.clear();
    }
    nav2_costmap_2d::StaticLayer::reset();
  }

  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override
  {
    nav2_costmap_2d::StaticLayer::updateBounds(
      robot_x, robot_y, robot_yaw, min_x, min_y, max_x, max_y);
    if (!enabled_) {
      return;
    }

    // Copy latest cloud pointer under short lock; never hold cloud_mutex_ and
    // *getMutex() at the same time, and never block either lock on TF lookup.
    sensor_msgs::msg::PointCloud2::SharedPtr cloud;
    {
      std::lock_guard<std::mutex> lock(cloud_mutex_);
      cloud = cloud_;
    }

    const rclcpp::Time now = clock_->now();
    const double now_s = now.seconds();
    bool have_transform = false;
    bool is_identity_tf = false;
    tf2::Transform transform;
    if (cloud && !cloud->header.frame_id.empty()) {
      const rclcpp::Time cloud_time(cloud->header.stamp, clock_->get_clock_type());
      const double age_s = (now - cloud_time).seconds();
      if (age_s >= -0.5 && age_s < 2.0) {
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
    }

    std::lock_guard<mutex_t> lock(*getMutex());
    if (!map_received_in_update_bounds_ || !costmap_ || size_x_ == 0 || size_y_ == 0) {
      return;
    }

    const size_t total = static_cast<size_t>(size_x_) * size_y_;
    const uint64_t current_gen = map_generation_.load(std::memory_order_acquire);
    if (synced_generation_ != current_gen || base_costs_.size() != total) {
      base_costs_.assign(costmap_, costmap_ + total);
      unlocked_until_.assign(total, -1.0);
      active_unlocked_.clear();
      synced_generation_ = current_gen;
    }

    if (have_transform) {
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
        if (!worldToMap(wx, wy, mx, my)) {
          continue;
        }
        const size_t idx = getIndex(mx, my);
        // Local 2.5D confirmed_free (GROUND) overrides both static LETHAL_OBSTACLE (254)
        // and static NO_INFORMATION (255) to FREE_SPACE (0) while covered (TTL=unlock_ttl_s_).
        // Uncovered cells naturally retain or expire back to their static base_costs_.
        if (base_costs_[idx] != nav2_costmap_2d::LETHAL_OBSTACLE &&
          base_costs_[idx] != nav2_costmap_2d::NO_INFORMATION)
        {
          continue;
        }
        if (unlocked_until_[idx] < 0.0) {
          active_unlocked_.push_back(idx);
        }
        unlocked_until_[idx] = now_s + unlock_ttl_s_;
        if (costmap_[idx] != nav2_costmap_2d::FREE_SPACE) {
          costmap_[idx] = nav2_costmap_2d::FREE_SPACE;
          *min_x = std::min(*min_x, wx - resolution_);
          *min_y = std::min(*min_y, wy - resolution_);
          *max_x = std::max(*max_x, wx + resolution_);
          *max_y = std::max(*max_y, wy + resolution_);
        }
      }
    }

    // Expire unlocked cells whose TTL has elapsed and restore static cost.
    size_t k = 0;
    while (k < active_unlocked_.size()) {
      const size_t idx = active_unlocked_[k];
      if (unlocked_until_[idx] > 0.0 && now_s > unlocked_until_[idx]) {
        costmap_[idx] = base_costs_[idx];
        unlocked_until_[idx] = -1.0;
        unsigned int mx = 0;
        unsigned int my = 0;
        indexToCells(static_cast<unsigned int>(idx), mx, my);
        double wx = 0.0;
        double wy = 0.0;
        mapToWorld(mx, my, wx, wy);
        *min_x = std::min(*min_x, wx - resolution_);
        *min_y = std::min(*min_y, wy - resolution_);
        *max_x = std::max(*max_x, wx + resolution_);
        *max_y = std::max(*max_y, wy + resolution_);
        active_unlocked_[k] = active_unlocked_.back();
        active_unlocked_.pop_back();
      } else {
        ++k;
      }
    }
  }

private:
  void deliverRefinedMap(nav_msgs::msg::OccupancyGrid::SharedPtr map)
  {
    std::lock_guard<mutex_t> lock(*getMutex());
    incomingMap(map);
    map_generation_.fetch_add(1, std::memory_order_release);
  }

  void refine(nav_msgs::msg::OccupancyGrid::SharedPtr original)
  {
    source_map_ = original;
    const double source = original->info.resolution;
    if (std::abs(source - resolution_target_) < 1e-6) {
      deliverRefinedMap(original);
      return;
    }
    auto map = std::make_shared<nav_msgs::msg::OccupancyGrid>(*original);
    const unsigned factor = std::max(1L, std::lround(source / resolution_target_));
    if (std::abs(source / resolution_target_ - factor) < 1e-5) {
      map->info.resolution = source / factor;
      map->info.width = original->info.width * factor;
      map->info.height = original->info.height * factor;
      map->data.resize(map->info.width * map->info.height);
      for (unsigned y = 0; y < map->info.height; ++y) {
        for (unsigned x = 0; x < map->info.width; ++x) {
          map->data[y * map->info.width + x] =
            original->data[(y / factor) * original->info.width + x / factor];
        }
      }
      deliverRefinedMap(map);
      return;
    }
    map->info.resolution = resolution_target_;
    const double target = map->info.resolution;
    map->info.width = std::ceil(original->info.width * source / target - 1e-5);
    map->info.height = std::ceil(original->info.height * source / target - 1e-5);
    map->data.resize(map->info.width * map->info.height);
    // Every output cell retains all source occupancy it overlaps. For the
    // field map (30 -> 10 cm), each source cell becomes exactly 3 x 3 cells.
    for (unsigned y = 0; y < map->info.height; ++y) {
      const unsigned y0 = std::floor(y * target / source + 1e-5);
      const unsigned y1 = std::min(
        original->info.height,
        static_cast<unsigned>(std::ceil((y + 1) * target / source - 1e-5)));
      for (unsigned x = 0; x < map->info.width; ++x) {
        const unsigned x0 = std::floor(x * target / source + 1e-5);
        const unsigned x1 = std::min(
          original->info.width,
          static_cast<unsigned>(std::ceil((x + 1) * target / source - 1e-5)));
        int value = 0;
        bool unknown = x0 >= x1 || y0 >= y1;
        for (unsigned sy = y0; sy < y1; ++sy) {
          for (unsigned sx = x0; sx < x1; ++sx) {
            const int v = original->data[sy * original->info.width + sx];
            unknown = unknown || v < 0;
            value = std::max(value, v);
          }
        }
        map->data[y * map->info.width + x] =
          unknown && value < lethal_threshold_ ? -1 : value;
      }
    }
    deliverRefinedMap(map);
  }

  nav_msgs::msg::OccupancyGrid::SharedPtr source_map_;
  double resolution_target_{0.10};
  std::string confirmed_free_topic_{"/navigation/traversability/confirmed_free"};
  double unlock_ttl_s_{15.0};
  bool fallback_latest_tf_{true};

  std::mutex cloud_mutex_;
  sensor_msgs::msg::PointCloud2::SharedPtr cloud_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr confirmed_free_sub_;

  std::atomic<uint64_t> map_generation_{0};
  uint64_t synced_generation_{0};
  std::vector<unsigned char> base_costs_;
  std::vector<double> unlocked_until_;
  std::vector<size_t> active_unlocked_;
};

}  // namespace outdoor_navigation

PLUGINLIB_EXPORT_CLASS(outdoor_navigation::UnlockableStaticLayer, nav2_costmap_2d::Layer)
