#include <algorithm>
#include <cmath>
#include <stdexcept>
#include "nav2_costmap_2d/static_layer.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace outdoor_navigation
{
// Keep the configured navigation grid spacing when the saved map is coarser.
// Static occupied/unknown areas are preserved; live layers then mark small cells.
class ResolutionStaticLayer : public nav2_costmap_2d::StaticLayer
{
public:
  void onInitialize() override
  {
    nav2_costmap_2d::StaticLayer::onInitialize();
    auto node = node_.lock();
    node->get_parameter("resolution", resolution_target_);
    map_sub_.reset();
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1));
    if (map_subscribe_transient_local_) qos.transient_local().reliable();
    map_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(map_topic_, qos,
      [this](nav_msgs::msg::OccupancyGrid::SharedPtr original) {
        refine(original);

      });
    if (subscribe_to_updates_) {
      map_update_sub_.reset();
      map_update_sub_ = node->create_subscription<map_msgs::msg::OccupancyGridUpdate>(
        map_topic_ + "_updates", rclcpp::QoS(10),
        [this](map_msgs::msg::OccupancyGridUpdate::ConstSharedPtr update) {
          if (!source_map_) return;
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
private:
  void refine(nav_msgs::msg::OccupancyGrid::SharedPtr original)
  {
    source_map_ = original;
        const double source = original->info.resolution;
        if (std::abs(source - resolution_target_) < 1e-6) {
          incomingMap(original);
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
          incomingMap(map);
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
          const unsigned y1 = std::min(original->info.height,
            static_cast<unsigned>(std::ceil((y + 1) * target / source - 1e-5)));
          for (unsigned x = 0; x < map->info.width; ++x) {
            const unsigned x0 = std::floor(x * target / source + 1e-5);
            const unsigned x1 = std::min(original->info.width,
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
        incomingMap(map);
  }
  nav_msgs::msg::OccupancyGrid::SharedPtr source_map_;
  double resolution_target_{0.10};
};
}
PLUGINLIB_EXPORT_CLASS(outdoor_navigation::ResolutionStaticLayer, nav2_costmap_2d::Layer)
