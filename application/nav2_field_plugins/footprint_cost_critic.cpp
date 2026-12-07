#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_mppi_controller/critic_function.hpp"
#include "nav2_mppi_controller/tools/utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace mppi::critics
{

// Exact rotated-rectangle collision scoring for MPPI against LETHAL_OBSTACLE (254)
// cells using a 2D summed-area table (SAT) O(1) circum-box fast path.
//
// No blind initial-step skipping:
// - Normal driving (no lethal cell overlapping the footprint at t = 0): checks
//   every rollout sample strictly from j = 0.
// - Existing graze at t = 0 (e.g. an operator walking close behind/beside):
//   allows trajectories that immediately move AWAY from the pre-existing overlap
//   without touching any NEW lethal cell and fully clear it within `exit_window_s_`,
//   while still blocking any motion into the obstacle or staying on top of it.
class FootprintCostCritic : public CriticFunction
{
public:
  void initialize() override
  {
    auto get = parameters_handler_->getParamGetter(name_);
    get(power_, "cost_power", 1);
    get(weight_, "cost_weight", 3.0f);
    get(critical_cost_, "critical_cost", 100.0f);
    get(near_collision_cost_, "near_collision_cost", 253);
    get(collision_cost_, "collision_cost", 1000000.0f);
    get(near_goal_distance_, "near_goal_distance", 1.0f);
    get(step_, "trajectory_point_step", 2);
    get(exit_window_s_, "exit_window_s", 1.20f);
    get(use_sat_fast_path_, "use_sat_fast_path", true);
  }

  void score(CriticData & data) override
  {
    if (!enabled_) {
      return;
    }
    const int step = std::max(1, step_);
    const int columns = static_cast<int>(data.trajectories.x.shape()[1]);
    if (columns <= 0) {
      return;
    }
    const int samples = (columns + step - 1) / step;
    if (samples == 0) {
      return;
    }
    auto & map = *costmap_ros_->getCostmap();
    const int width = static_cast<int>(map.getSizeInCellsX());
    const int height = static_cast<int>(map.getSizeInCellsY());
    if (width <= 0 || height <= 0) {
      return;
    }
    const bool track_unknown = costmap_ros_->getLayeredCostmap()->isTrackingUnknown();
    const auto * cells = map.getCharMap();

    const int stride = width + 1;
    buildPrefixTables(cells, width, height, track_unknown, nullptr, occupied_, sat_);

    const auto & footprint = costmap_ros_->getRobotFootprint();
    if (footprint.empty()) {
      return;
    }
    const auto [rear, front] = std::minmax_element(footprint.begin(), footprint.end(),
      [](const auto & a, const auto & b) {return a.x < b.x;});
    const auto [right, left] = std::minmax_element(footprint.begin(), footprint.end(),
      [](const auto & a, const auto & b) {return a.y < b.y;});
    const Rectangle body{
      (front->x + rear->x) * 0.5, (left->y + right->y) * 0.5,
      (front->x - rear->x) * 0.5, (left->y - right->y) * 0.5};

    const double max_x_ext = std::max(std::abs(front->x), std::abs(rear->x));
    const double max_y_ext = std::max(std::abs(left->y), std::abs(right->y));
    const double circum_radius = std::hypot(max_x_ext, max_y_ext);

    // Check if the current t = 0 robot footprint is already grazed by any lethal cell.
    const auto & p0 = data.state.pose.pose.position;
    const auto & q0 = data.state.pose.pose.orientation;
    const double yaw0 = std::atan2(
      2.0 * (q0.w * q0.z + q0.x * q0.y),
      1.0 - 2.0 * (q0.y * q0.y + q0.z * q0.z));
    bool has_initial_overlap = false;
    int exit_col = 0;
    if (exit_window_s_ > 0.0f &&
      collectInitialOverlap(map, p0.x, p0.y, yaw0, body, stride, width, height))
    {
      has_initial_overlap = true;
      buildPrefixTables(
        cells, width, height, track_unknown, initial_overlap_mask_.data(),
        occupied_new_, sat_new_);
      const float dt = data.model_dt > 1e-6f ? data.model_dt : 0.05f;
      exit_col = std::min(columns - 1, std::max(1, static_cast<int>(std::ceil(exit_window_s_ / dt))));
    }

    const double origin_x = map.getOriginX();
    const double origin_y = map.getOriginY();
    const double resolution = map.getResolution();
    const double inv_res = 1.0 / resolution;
    const bool near_goal = utils::withinPositionGoalTolerance(
      near_goal_distance_, data.state.pose.pose, data.goal);
    const float scale = weight_ / (254.0f * samples);
    bool all_collide = true;

    const size_t batch = data.trajectories.x.shape()[0];
    for (size_t i = 0; i < batch; ++i) {
      float total = 0.0f;
      bool collides = false;
      for (int j = 0; j < columns; j += step) {
        const double x = data.trajectories.x(i, j);
        const double y = data.trajectories.y(i, j);
        const bool use_new_only = has_initial_overlap && (j < exit_col);
        const auto & occ_tbl = use_new_only ? occupied_new_ : occupied_;
        const auto & sat_tbl = use_new_only ? sat_new_ : sat_;

        bool needs_exact_check = true;
        if (use_sat_fast_path_) {
          const int c_left = static_cast<int>(std::floor((x - circum_radius - origin_x) * inv_res));
          const int c_right = static_cast<int>(std::floor((x + circum_radius - origin_x) * inv_res));
          const int c_bottom = static_cast<int>(std::floor((y - circum_radius - origin_y) * inv_res));
          const int c_top = static_cast<int>(std::floor((y + circum_radius - origin_y) * inv_res));
          if (c_left >= 0 && c_right < width && c_bottom >= 0 && c_top < height) {
            if (satBoxCount(sat_tbl, c_left, c_bottom, c_right, c_top, stride) == 0) {
              needs_exact_check = false;
            }
          }
        }

        const double yaw = data.trajectories.yaws(i, j);
        if (needs_exact_check &&
          collision(map, x, y, yaw, body, stride, occ_tbl, sat_tbl))
        {
          total = collision_cost_;
          collides = true;
          break;
        }
        // When exiting a pre-existing graze within exit_window_s_, add a progressive
        // soft penalty for each step that still overlaps the initial cells so MPPI
        // strongly prefers trajectories that move out of the graze immediately.
        if (use_new_only &&
          collision(map, x, y, yaw, body, stride, occupied_, sat_))
        {
          total += critical_cost_ * (1.0f + static_cast<float>(j) / static_cast<float>(exit_col));
        }

        unsigned int mx = 0;
        unsigned int my = 0;
        if (!map.worldToMap(x, y, mx, my)) {
          total = collision_cost_;
          collides = true;
          break;
        }
        const auto cost = map.getCost(mx, my);
        if (cost >= near_collision_cost_) {
          total += critical_cost_;
        } else if (!near_goal) {
          total += cost;
        }
      }
      all_collide &= collides;
      data.costs(i) += power_ > 1 ? std::pow(total * scale, power_) : total * scale;
    }
    data.fail_flag = all_collide;
  }

private:
  struct Rectangle
  {
    double center_x;
    double center_y;
    double half_length;
    double half_width;
  };

  static inline bool occupied(unsigned char cost, bool track_unknown)
  {
    using namespace nav2_costmap_2d;
    return cost == LETHAL_OBSTACLE || (cost == NO_INFORMATION && !track_unknown);
  }

  void buildPrefixTables(
    const unsigned char * cells, int width, int height, bool track_unknown,
    const uint8_t * ignore_mask, std::vector<int> & occ_out, std::vector<int> & sat_out) const
  {
    const int stride = width + 1;
    occ_out.resize(static_cast<size_t>(stride) * height);
    if (use_sat_fast_path_) {
      sat_out.resize(static_cast<size_t>(stride) * (height + 1));
      std::fill(sat_out.begin(), sat_out.begin() + stride, 0);
      for (int y = 0; y < height; ++y) {
        auto * row = occ_out.data() + y * stride;
        const auto * prev_sat = sat_out.data() + y * stride;
        auto * curr_sat = sat_out.data() + (y + 1) * stride;
        row[0] = 0;
        curr_sat[0] = 0;
        const auto * map_row = cells + y * width;
        const auto * ign_row = ignore_mask ? (ignore_mask + y * width) : nullptr;
        for (int x = 0; x < width; ++x) {
          const bool ign = ign_row && ign_row[x] != 0;
          const int occ = (!ign && occupied(map_row[x], track_unknown)) ? 1 : 0;
          row[x + 1] = row[x] + occ;
          curr_sat[x + 1] = prev_sat[x + 1] + row[x + 1];
        }
      }
    } else {
      for (int y = 0; y < height; ++y) {
        auto * row = occ_out.data() + y * stride;
        row[0] = 0;
        const auto * map_row = cells + y * width;
        const auto * ign_row = ignore_mask ? (ignore_mask + y * width) : nullptr;
        for (int x = 0; x < width; ++x) {
          const bool ign = ign_row && ign_row[x] != 0;
          row[x + 1] = row[x] + ((!ign && occupied(map_row[x], track_unknown)) ? 1 : 0);
        }
      }
    }
  }

  static inline int satBoxCount(
    const std::vector<int> & sat, int left, int bottom, int right, int top, int stride)
  {
    return sat[(top + 1) * stride + (right + 1)]
      - sat[bottom * stride + (right + 1)]
      - sat[(top + 1) * stride + left]
      + sat[bottom * stride + left];
  }

  bool collectInitialOverlap(
    const nav2_costmap_2d::Costmap2D & map, double x, double y, double yaw,
    const Rectangle & body, int stride, int width, int height)
  {
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    x += body.center_x * c - body.center_y * s;
    y += body.center_x * s + body.center_y * c;
    const double ac = std::abs(c);
    const double as = std::abs(s);
    const double dx = body.half_length * ac + body.half_width * as;
    const double dy = body.half_length * as + body.half_width * ac;
    unsigned int left = 0, right = 0, bottom = 0, top = 0;
    if (!map.worldToMap(x - dx, y - dy, left, bottom) ||
      !map.worldToMap(x + dx, y + dy, right, top))
    {
      return false;
    }
    if (use_sat_fast_path_ &&
      satBoxCount(
        sat_, static_cast<int>(left), static_cast<int>(bottom),
        static_cast<int>(right), static_cast<int>(top), stride) == 0)
    {
      return false;
    }

    const double res = map.getResolution();
    const double origin_x = map.getOriginX();
    const double origin_y = map.getOriginY();
    // Exact CAD+5cm rectangle check on cell centers (no extra +0.71*res inflation on 10 cm grids).
    const double lim_l = body.half_length;
    const double lim_w = body.half_width;
    bool found = false;
    for (unsigned int my = bottom; my <= top; ++my) {
      const auto * row = occupied_.data() + static_cast<size_t>(my) * stride;
      if (row[right + 1] == row[left]) {
        continue;
      }
      const double wy = origin_y + (my + 0.5) * res - y;
      for (unsigned int mx = left; mx <= right; ++mx) {
        if (row[mx + 1] == row[mx]) {
          continue;
        }
        const double wx = origin_x + (mx + 0.5) * res - x;
        if (std::abs(wx * c + wy * s) <= lim_l &&
          std::abs(-wx * s + wy * c) <= lim_w)
        {
          if (!found) {
            initial_overlap_mask_.assign(static_cast<size_t>(width) * height, 0);
            found = true;
          }
          initial_overlap_mask_[static_cast<size_t>(my) * width + mx] = 1;
        }
      }
    }
    return found;
  }

  bool collision(
    const nav2_costmap_2d::Costmap2D & map, double x, double y, double yaw,
    const Rectangle & body, int stride,
    const std::vector<int> & occ_tbl, const std::vector<int> & sat_tbl) const
  {
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    x += body.center_x * c - body.center_y * s;
    y += body.center_x * s + body.center_y * c;
    const double ac = std::abs(c);
    const double as = std::abs(s);
    const double dx = body.half_length * ac + body.half_width * as;
    const double dy = body.half_length * as + body.half_width * ac;
    unsigned int left = 0, right = 0, bottom = 0, top = 0;
    if (!map.worldToMap(x - dx, y - dy, left, bottom) ||
      !map.worldToMap(x + dx, y + dy, right, top))
    {
      return true;
    }

    if (use_sat_fast_path_ &&
      satBoxCount(
        sat_tbl, static_cast<int>(left), static_cast<int>(bottom),
        static_cast<int>(right), static_cast<int>(top), stride) == 0)
    {
      return false;
    }

    const double res = map.getResolution();
    const double origin_x = map.getOriginX();
    const double origin_y = map.getOriginY();
    // Exact CAD+5cm rectangle check on cell centers (no extra +0.71*res inflation on 10 cm grids).
    const double lim_l = body.half_length;
    const double lim_w = body.half_width;
    for (unsigned int my = bottom; my <= top; ++my) {
      const auto * row = occ_tbl.data() + static_cast<size_t>(my) * stride;
      if (row[right + 1] == row[left]) {
        continue;
      }
      const double wy = origin_y + (my + 0.5) * res - y;
      for (unsigned int mx = left; mx <= right; ++mx) {
        if (row[mx + 1] == row[mx]) {
          continue;
        }
        const double wx = origin_x + (mx + 0.5) * res - x;
        if (std::abs(wx * c + wy * s) <= lim_l &&
          std::abs(-wx * s + wy * c) <= lim_w)
        {
          return true;
        }
      }
    }
    return false;
  }

  std::vector<int> occupied_;
  std::vector<int> sat_;
  std::vector<int> occupied_new_;
  std::vector<int> sat_new_;
  std::vector<uint8_t> initial_overlap_mask_;
  unsigned int power_{1};
  unsigned int near_collision_cost_{253};
  int step_{2};
  float exit_window_s_{1.20f};
  float weight_{3.0f};
  float critical_cost_{100.0f};
  float collision_cost_{1000000.0f};
  float near_goal_distance_{1.0f};
  bool use_sat_fast_path_{true};
};

}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::FootprintCostCritic, mppi::critics::CriticFunction)
