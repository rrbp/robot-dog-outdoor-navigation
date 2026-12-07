#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <vector>

#include "nav2_core/smoother_exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_smoother/simple_smoother.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"

namespace outdoor_navigation
{

static double wrapAngle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

class ForwardTangentSmoother : public nav2_smoother::SimpleSmoother
{
public:
  bool smooth(nav_msgs::msg::Path & path, const rclcpp::Duration & max_time) override
  {
    if (path.poses.empty()) {
      throw nav2_core::InvalidPath("Received empty path");
    }
    if (path.poses.size() == 1) {
      return true;
    }
    const bool completed = SimpleSmoother::smooth(path, max_time);
    auto current = path.poses.begin();
    const auto goal = std::prev(path.poses.end());
    auto orientation = goal->pose.orientation;
    for (auto next = std::next(current); next != path.poses.end(); ++next) {
      const double dx = next->pose.position.x - current->pose.position.x;
      const double dy = next->pose.position.y - current->pose.position.y;
      if (std::abs(dx) < 1e-4 && std::abs(dy) < 1e-4) {
        continue;
      }
      orientation = nav2_util::geometry_utils::orientationAroundZAxis(std::atan2(dy, dx));
      for (; current != next; ++current) {
        current->pose.orientation = orientation;
      }
    }
    for (; current != goal; ++current) {
      current->pose.orientation = orientation;
    }
    return completed;
  }
};

// Cost- and footprint-checked global path smoother for SmacPlannerLattice.
// Removes artificial 16-heading sawtooth kinks and unnecessary mid-road in-place
// rotation stops via cost-preserving Line-of-Sight shortcutting + smooth
// quadratic Bezier corner fillets, while strictly preserving collision safety,
// road-center clearance (SoftClearanceLayer), and start/goal orientation contracts.
class LatticeIdentitySmoother : public nav2_smoother::SimpleSmoother
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_sub,
    std::shared_ptr<nav2_costmap_2d::FootprintSubscriber> footprint_sub) override
  {
    nav2_smoother::SimpleSmoother::configure(parent, name, tf, costmap_sub, footprint_sub);
    footprint_sub_ = footprint_sub;
  }

  void cleanup() override
  {
    footprint_sub_.reset();
    nav2_smoother::SimpleSmoother::cleanup();
  }

  bool smooth(nav_msgs::msg::Path & path, const rclcpp::Duration &) override
  {
    if (path.poses.empty()) {
      throw nav2_core::InvalidPath("Received empty lattice path");
    }
    if (path.poses.size() < 6 || !costmap_sub_) {
      return true;
    }
    auto costmap_shared = costmap_sub_->getCostmap();
    if (!costmap_shared) {
      return true;
    }
    const auto * costmap = costmap_shared.get();
    if (costmap->getSizeInCellsX() == 0 || costmap->getSizeInCellsY() == 0) {
      return true;
    }

    // Read footprint bounds (fallback to padded Lite3 dimensions).
    FootprintBox box{-0.40, 0.25, -0.24, 0.24};
    if (footprint_sub_) {
      std::vector<geometry_msgs::msg::Point> fp;
      std_msgs::msg::Header fp_hdr;
      if (footprint_sub_->getFootprintRaw(fp, fp_hdr) && fp.size() >= 3) {
        double minx = 1e9, maxx = -1e9, miny = 1e9, maxy = -1e9;
        for (const auto & pt : fp) {
          minx = std::min(minx, pt.x);
          maxx = std::max(maxx, pt.x);
          miny = std::min(miny, pt.y);
          maxy = std::max(maxy, pt.y);
        }
        if (minx < maxx && miny < maxy) {
          box = {minx, maxx, miny, maxy};
        }
      }
    }

    const nav_msgs::msg::Path original = path;
    const double start_yaw = tf2::getYaw(original.poses.front().pose.orientation);
    const double goal_yaw = tf2::getYaw(original.poses.back().pose.orientation);
    const auto header = original.header;

    // 1. Extract deduplicated XY polyline across the entire path (stripping mid-path
    //    duplicate rotationEdge vertices so LOS shortcutting can pull straight across
    //    artificial 16-heading sawtooth kinks!).
    std::vector<XY> pts;
    pts.reserve(original.poses.size());
    for (const auto & ps : original.poses) {
      const XY p{ps.pose.position.x, ps.pose.position.y};
      if (pts.empty() || std::hypot(p.x - pts.back().x, p.y - pts.back().y) > 1e-4) {
        pts.push_back(p);
      }
    }
    const size_t n = pts.size();
    if (n < 6) {
      return true;
    }

    // Precompute arc length and cost profile on deduplicated polyline.
    std::vector<double> arc(n, 0.0);
    std::vector<double> orig_costs(n, 0.0);
    std::vector<double> cost_prefix(n + 1, 0.0);
    for (size_t i = 0; i < n; ++i) {
      if (i > 0) {
        arc[i] = arc[i - 1] + std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
      }
      unsigned char cc = 0;
      if (cellSafe(pts[i].x, pts[i].y, costmap, nav2_costmap_2d::LETHAL_OBSTACLE, cc)) {
        orig_costs[i] = static_cast<double>(cc);
      } else {
        orig_costs[i] = 200.0;
      }
      cost_prefix[i + 1] = cost_prefix[i] + orig_costs[i];
    }
    if (arc.back() < 0.8) {
      return true;
    }

    // 2. Cost-preserving greedy Line-of-Sight shortcutting (up to 90 m per jump).
    //    Also runs a second reverse-pass pruning redundant intermediate anchors
    //    (e.g. if anchor k-1 -> anchor k+1 is directly safe!).
    std::vector<XY> anchors;
    anchors.push_back(pts[0]);
    size_t i = 0;
    while (i + 1 < n) {
      size_t max_j = i + 1;
      while (max_j + 1 < n && (arc[max_j + 1] - arc[i]) <= 90.0) {
        ++max_j;
      }
      auto try_jump = [&](size_t j) -> bool {
        const double orig_avg = (cost_prefix[j + 1] - cost_prefix[i]) / static_cast<double>(j - i + 1);
        double orig_max = std::max(orig_costs[i], orig_costs[j]);
        const size_t step = std::max<size_t>(1, (j - i) / 40);
        for (size_t k = i; k <= j; k += step) {
          orig_max = std::max(orig_max, orig_costs[k]);
        }
        const double max_allowed = std::min(220.0, std::max(orig_max + 6.0, 25.0));
        const double max_avg = std::min(160.0, orig_avg + 5.0);
        return segmentSafe(pts[i], pts[j], costmap, box, max_allowed, max_avg);
      };

      size_t best_j = i + 1;
      if (max_j > i + 1 && try_jump(max_j)) {
        best_j = max_j;
      } else {
        const size_t stride = std::max<size_t>(1, (max_j - i) / 32);
        size_t found_coarse = i + 1;
        for (size_t j = max_j; j > i + 1; ) {
          if (try_jump(j)) {
            found_coarse = j;
            break;
          }
          if (j <= i + 1 + stride) {
            break;
          }
          j -= stride;
        }
        best_j = found_coarse;
        const size_t hi = std::min(max_j, found_coarse + stride);
        for (size_t j = hi; j > found_coarse; --j) {
          if (try_jump(j)) {
            best_j = j;
            break;
          }
        }
      }
      anchors.push_back(pts[best_j]);
      i = best_j;
    }

    // Secondary anchor-level pruning: collapse A[k-1] -> A[k+1] whenever clean.
    bool changed = true;
    int prune_passes = 0;
    while (changed && anchors.size() >= 3 && prune_passes++ < 4) {
      changed = false;
      std::vector<XY> pruned;
      pruned.push_back(anchors[0]);
      size_t k = 0;
      while (k + 1 < anchors.size()) {
        size_t next_k = k + 1;
        for (size_t m = std::min(anchors.size() - 1, k + 4); m > k + 1; --m) {
          if (std::hypot(anchors[m].x - anchors[k].x, anchors[m].y - anchors[k].y) <= 100.0 &&
              segmentSafe(anchors[k], anchors[m], costmap, box, 25.0, 6.0))
          {
            next_k = m;
            changed = true;
            break;
          }
        }
        pruned.push_back(anchors[next_k]);
        k = next_k;
      }
      anchors = std::move(pruned);
    }

    // 3. Round interior corners with collision-checked quadratic Bezier fillets
    //    and resample densely at 0.05 m spacing.
    std::vector<XY> dense;
    dense.reserve(static_cast<size_t>(arc.back() / 0.05) + 64);

    auto appendLine = [&](const XY & p0, const XY & p1) {
      const double d = std::hypot(p1.x - p0.x, p1.y - p0.y);
      if (d < 1e-4) return;
      const int steps = std::max(1, static_cast<int>(std::ceil(d / 0.05)));
      const int start_k = dense.empty() ? 0 : 1;
      for (int k = start_k; k <= steps; ++k) {
        const double u = static_cast<double>(k) / steps;
        dense.push_back({p0.x + u * (p1.x - p0.x), p0.y + u * (p1.y - p0.y)});
      }
    };

    XY cursor = anchors[0];
    dense.push_back(cursor);
    for (size_t k = 1; k + 1 < anchors.size(); ++k) {
      const XY & prev = cursor;
      const XY & corner = anchors[k];
      const XY & next = anchors[k + 1];
      const double din = std::hypot(corner.x - prev.x, corner.y - prev.y);
      const double dout = std::hypot(next.x - corner.x, next.y - corner.y);
      if (din < 0.15 || dout < 0.15) {
        appendLine(prev, corner);
        cursor = corner;
        continue;
      }
      const double yaw_in = std::atan2(corner.y - prev.y, corner.x - prev.x);
      const double yaw_out = std::atan2(next.y - corner.y, next.x - corner.x);
      const double turn = std::abs(wrapAngle(yaw_out - yaw_in));
      if (turn < 0.05 || turn > 1.45) {
        appendLine(prev, corner);
        cursor = corner;
        continue;
      }

      bool filleted = false;
      for (double scale : {1.0, 0.6, 0.35}) {
        const double r = scale * std::min({2.2, 0.44 * din, 0.44 * dout});
        if (r < 0.18) break;
        const XY q0{corner.x - r * std::cos(yaw_in), corner.y - r * std::sin(yaw_in)};
        const XY q2{corner.x + r * std::cos(yaw_out), corner.y + r * std::sin(yaw_out)};
        const int arc_steps = std::max(4, static_cast<int>(std::ceil((2.0 * r) / 0.05)));
        std::vector<XY> arc_pts;
        arc_pts.reserve(arc_steps + 1);
        bool arc_ok = true;
        for (int m = 0; m <= arc_steps; ++m) {
          const double u = static_cast<double>(m) / arc_steps;
          const double om = 1.0 - u;
          const double bx = om * om * q0.x + 2.0 * om * u * corner.x + u * u * q2.x;
          const double by = om * om * q0.y + 2.0 * om * u * corner.y + u * u * q2.y;
          const double tx = 2.0 * om * (corner.x - q0.x) + 2.0 * u * (q2.x - corner.x);
          const double ty = 2.0 * om * (corner.y - q0.y) + 2.0 * u * (q2.y - corner.y);
          const double byaw = std::atan2(ty, tx);
          double cc = 0.0;
          if (!poseSafe(bx, by, byaw, costmap, box, cc) || cc > 60.0) {
            arc_ok = false;
            break;
          }
          arc_pts.push_back({bx, by});
        }
        if (arc_ok) {
          appendLine(prev, q0);
          for (size_t m = 1; m < arc_pts.size(); ++m) {
            dense.push_back(arc_pts[m]);
          }
          cursor = q2;
          filleted = true;
          break;
        }
      }
      if (!filleted) {
        appendLine(prev, corner);
        cursor = corner;
      }
    }
    appendLine(cursor, anchors.back());

    if (dense.size() < 2) {
      return true;
    }

    // 4. Assemble PoseStamped path with forward tangent headings, plus clean
    //    start/corner/goal in-place rotation edges ONLY where physically needed.
    nav_msgs::msg::Path candidate;
    candidate.header = header;
    candidate.poses.reserve(dense.size() + 16);

    const double depart_yaw = std::atan2(dense[1].y - dense[0].y, dense[1].x - dense[0].x);
    if (std::abs(wrapAngle(depart_yaw - start_yaw)) > 0.55) {
      // Robot starts facing significantly away from smoothed departure line:
      // emit a safe initial in-place pivot if collision-free, else keep original.
      if (!rotationSafe(dense[0].x, dense[0].y, start_yaw, depart_yaw, costmap, box)) {
        return true;
      }
      geometry_msgs::msg::PoseStamped p0;
      p0.header = header;
      p0.pose.position.x = dense[0].x;
      p0.pose.position.y = dense[0].y;
      p0.pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(start_yaw);
      candidate.poses.push_back(p0);
    }

    for (size_t k = 0; k < dense.size(); ++k) {
      double yaw = 0.0;
      if (k + 1 < dense.size()) {
        yaw = std::atan2(dense[k + 1].y - dense[k].y, dense[k + 1].x - dense[k].x);
      } else {
        yaw = std::atan2(dense[k].y - dense[k - 1].y, dense[k].x - dense[k - 1].x);
      }
      if (!candidate.poses.empty()) {
        const auto & last = candidate.poses.back().pose;
        const double dxy = std::hypot(dense[k].x - last.position.x, dense[k].y - last.position.y);
        const double prev_yaw = tf2::getYaw(last.orientation);
        if (dxy > 1e-4 && std::abs(wrapAngle(yaw - prev_yaw)) > 0.90) {
          if (!rotationSafe(dense[k].x, dense[k].y, prev_yaw, yaw, costmap, box)) {
            return true;
          }
          geometry_msgs::msg::PoseStamped piv;
          piv.header = header;
          piv.pose.position.x = dense[k].x;
          piv.pose.position.y = dense[k].y;
          piv.pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(prev_yaw);
          candidate.poses.push_back(piv);
        }
      }
      geometry_msgs::msg::PoseStamped ps;
      ps.header = header;
      ps.pose.position.x = dense[k].x;
      ps.pose.position.y = dense[k].y;
      ps.pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(yaw);
      candidate.poses.push_back(ps);
    }

    // Match exact final goal yaw (emit clean terminal rotationEdge if needed).
    const double arrive_yaw = tf2::getYaw(candidate.poses.back().pose.orientation);
    if (std::abs(wrapAngle(goal_yaw - arrive_yaw)) > 0.15) {
      if (!rotationSafe(dense.back().x, dense.back().y, arrive_yaw, goal_yaw, costmap, box)) {
        return true;
      }
      geometry_msgs::msg::PoseStamped pg = original.poses.back();
      pg.header = header;
      candidate.poses.push_back(pg);
    } else {
      candidate.poses.back().pose.orientation = original.poses.back().pose.orientation;
    }

    // 5. Final full-path collision audit (guaranteed zero collisions; safe fallback on any issue).
    for (const auto & ps : candidate.poses) {
      double c = 0.0;
      if (!std::isfinite(ps.pose.position.x) || !std::isfinite(ps.pose.position.y) ||
          !poseSafe(ps.pose.position.x, ps.pose.position.y, tf2::getYaw(ps.pose.orientation), costmap, box, c))
      {
        return true;
      }
    }

    path = std::move(candidate);
    return true;
  }

private:
  struct FootprintBox { double minx, maxx, miny, maxy; };
  struct XY { double x, y; };

  static bool cellSafe(
    double wx, double wy, const nav2_costmap_2d::Costmap2D * cm,
    unsigned char limit, unsigned char & out_cost)
  {
    unsigned int mx = 0, my = 0;
    if (!cm->worldToMap(wx, wy, mx, my)) {
      return false;
    }
    const unsigned char c = cm->getCost(mx, my);
    out_cost = c;
    if (c == nav2_costmap_2d::NO_INFORMATION || c >= limit) {
      return false;
    }
    return true;
  }

  static bool poseSafe(
    double x, double y, double yaw,
    const nav2_costmap_2d::Costmap2D * cm,
    const FootprintBox & box,
    double & center_cost_out)
  {
    unsigned char cc = 0;
    if (!cellSafe(x, y, cm, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE, cc)) {
      return false;
    }
    center_cost_out = static_cast<double>(cc);
    const double co = std::cos(yaw), si = std::sin(yaw);
    const double mx = 0.5 * (box.minx + box.maxx);
    const double my = 0.5 * (box.miny + box.maxy);
    const double pts[8][2] = {
      {box.maxx, box.maxy}, {box.maxx, box.miny},
      {box.minx, box.maxy}, {box.minx, box.miny},
      {box.maxx, my}, {box.minx, my},
      {mx, box.maxy}, {mx, box.miny}
    };
    for (int k = 0; k < 8; ++k) {
      const double wx = x + co * pts[k][0] - si * pts[k][1];
      const double wy = y + si * pts[k][0] + co * pts[k][1];
      unsigned char pc = 0;
      if (!cellSafe(wx, wy, cm, nav2_costmap_2d::LETHAL_OBSTACLE, pc)) {
        return false;
      }
    }
    return true;
  }

  static bool rotationSafe(
    double x, double y, double yaw0, double yaw1,
    const nav2_costmap_2d::Costmap2D * cm,
    const FootprintBox & box)
  {
    const double da = wrapAngle(yaw1 - yaw0);
    const int steps = std::max(2, static_cast<int>(std::ceil(std::abs(da) / 0.08)));
    for (int k = 0; k <= steps; ++k) {
      const double yaw = yaw0 + da * (static_cast<double>(k) / steps);
      double c = 0.0;
      if (!poseSafe(x, y, yaw, cm, box, c)) {
        return false;
      }
    }
    return true;
  }

  static bool segmentSafe(
    const XY & a, const XY & b,
    const nav2_costmap_2d::Costmap2D * cm,
    const FootprintBox & box,
    double max_allowed_cost,
    double max_avg_cost)
  {
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double len = std::hypot(dx, dy);
    if (len < 1e-4) {
      return true;
    }
    const double yaw = std::atan2(dy, dx);
    const int steps = std::max(2, static_cast<int>(std::ceil(len / 0.05)));
    double sum_cost = 0.0;
    for (int k = 0; k <= steps; ++k) {
      const double u = static_cast<double>(k) / steps;
      double c = 0.0;
      if (!poseSafe(a.x + u * dx, a.y + u * dy, yaw, cm, box, c)) {
        return false;
      }
      if (c > max_allowed_cost) {
        return false;
      }
      sum_cost += c;
    }
    const double avg = sum_cost / (steps + 1);
    return avg <= max_avg_cost;
  }

  std::shared_ptr<nav2_costmap_2d::FootprintSubscriber> footprint_sub_;
};

}  // namespace outdoor_navigation

PLUGINLIB_EXPORT_CLASS(outdoor_navigation::ForwardTangentSmoother, nav2_core::Smoother)
PLUGINLIB_EXPORT_CLASS(outdoor_navigation::LatticeIdentitySmoother, nav2_core::Smoother)
