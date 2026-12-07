#include <algorithm>
#include <mutex>

#include "nav2_costmap_2d/inflation_layer.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace outdoor_navigation
{
// Apply a traversable cost gradient after the regular global inflation layer.
// Nav2 owns obstacle detection, incremental bounds and clearing. Only the
// distance-to-cost lookup differs from its usual inflation profile.
class SoftClearanceLayer : public nav2_costmap_2d::InflationLayer
{
public:
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master, int min_i, int min_j, int max_i, int max_j) override
  {
    std::lock_guard<mutex_t> lock(*getMutex());
    // The base layer may rebuild the small kernel on a footprint, resolution
    // or parameter change. Refresh the soft values before each application.
    for (size_t i = 0; i < cached_costs_.size(); ++i) {
      const double d = cached_distances_[i] * resolution_;
      if (d == 0.0) {
        cached_costs_[i] = nav2_costmap_2d::LETHAL_OBSTACLE;
      } else {
        const double weight = inflation_radius_ > 0.0 ?
          std::clamp(1.0 - d / inflation_radius_, 0.0, 1.0) : 0.0;
        cached_costs_[i] = static_cast<unsigned char>(200.0 * weight);
      }
    }
    nav2_costmap_2d::InflationLayer::updateCosts(master, min_i, min_j, max_i, max_j);
  }
};
}  // namespace outdoor_navigation

PLUGINLIB_EXPORT_CLASS(outdoor_navigation::SoftClearanceLayer, nav2_costmap_2d::Layer)
