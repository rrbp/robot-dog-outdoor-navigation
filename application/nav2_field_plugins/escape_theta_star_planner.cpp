#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <queue>
#include <string>
#include <utility>
#include <vector>

#include "nav2_core/planner_exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_theta_star_planner/theta_star_planner.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace outdoor_navigation
{

// Subclass of nav2_theta_star_planner::ThetaStarPlanner that exempts the start
// (and when needed, non-lethal goal) neighborhood from hard rejection on
// INSCRIBED (253), UNKNOWN (255), or grazed LETHAL (254) start cells, while
// keeping the entire mid-path search strictly on native ThetaStar rules
// (avoiding 253/254/255 so the robot never squeezes through narrow gaps).
class ThetaStarPlanner : public nav2_theta_star_planner::ThetaStarPlanner
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    nav2_theta_star_planner::ThetaStarPlanner::configure(parent, name, tf, costmap_ros);
    costmap_ros_ = costmap_ros;
    auto node = parent.lock();
    if (node) {
      nav2_util::declare_parameter_if_not_declared(
        node, name + ".start_escape_radius_m", rclcpp::ParameterValue(1.0));
      nav2_util::declare_parameter_if_not_declared(
        node, name + ".goal_escape_radius_m", rclcpp::ParameterValue(0.6));
      node->get_parameter(name + ".start_escape_radius_m", start_escape_radius_m_);
      node->get_parameter(name + ".goal_escape_radius_m", goal_escape_radius_m_);
    }
  }

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancel_checker) override
  {
    if (!planner_ || !planner_->costmap_) {
      throw nav2_core::PlannerException("ThetaStarPlanner costmap is not initialized");
    }
    auto * costmap = planner_->costmap_;
    const int size_x = static_cast<int>(costmap->getSizeInCellsX());
    const int size_y = static_cast<int>(costmap->getSizeInCellsY());
    if (size_x <= 0 || size_y <= 0) {
      throw nav2_core::PlannerException("ThetaStarPlanner received empty costmap");
    }

    unsigned int usx = 0, usy = 0, ugx = 0, ugy = 0;
    if (!costmap->worldToMap(start.pose.position.x, start.pose.position.y, usx, usy)) {
      throw nav2_core::StartOutsideMapBounds("Start coordinates are outside map bounds");
    }
    if (!costmap->worldToMap(goal.pose.position.x, goal.pose.position.y, ugx, ugy)) {
      throw nav2_core::GoalOutsideMapBounds("Goal coordinates are outside map bounds");
    }
    const int sx = static_cast<int>(usx);
    const int sy = static_cast<int>(usy);
    const int gx = static_cast<int>(ugx);
    const int gy = static_cast<int>(ugy);

    const bool start_safe = isThetaSafe(costmap, sx, sy);
    const bool goal_safe = isThetaSafe(costmap, gx, gy);

    // Fast path: both start and goal are already natively safe for ThetaStar.
    if (start_safe && goal_safe) {
      return nav2_theta_star_planner::ThetaStarPlanner::createPlan(start, goal, cancel_checker);
    }

    const unsigned char start_cost = costmap->getCost(sx, sy);
    const unsigned char goal_cost = costmap->getCost(gx, gy);

    std::vector<EscapeCandidate> start_cands;
    if (start_safe) {
      start_cands.push_back(EscapeCandidate{sx, sy, {}});
    } else {
      start_cands = findEscapeCandidates(
        costmap, sx, sy, start_escape_radius_m_, /*allow_leave_lethal=*/true);
    }

    std::vector<EscapeCandidate> goal_cands;
    if (goal_safe) {
      goal_cands.push_back(EscapeCandidate{gx, gy, {}});
    } else if (goal_cost != nav2_costmap_2d::LETHAL_OBSTACLE) {
      // Allow goal escape from INSCRIBED (253) or UNKNOWN (255), never across/out of LETHAL (254).
      goal_cands = findEscapeCandidates(
        costmap, gx, gy, goal_escape_radius_m_, /*allow_leave_lethal=*/false);
    }

    if (start_cands.empty()) {
      throw nav2_core::StartOccupied(
        "ThetaStarPlanner could not escape occupied start (cost=" +
        std::to_string(static_cast<int>(start_cost)) + ")");
    }
    if (goal_cands.empty()) {
      throw nav2_core::GoalOccupied(
        "ThetaStarPlanner could not escape occupied goal (cost=" +
        std::to_string(static_cast<int>(goal_cost)) + ")");
    }

    for (const auto & sc : start_cands) {
      for (const auto & gc : goal_cands) {
        if (cancel_checker && cancel_checker()) {
          throw nav2_core::PlannerCancelled("Planner cancelled during start/goal escape");
        }
        geometry_msgs::msg::PoseStamped eff_start = start;
        if (!sc.chain.empty()) {
          double wx = 0.0, wy = 0.0;
          costmap->mapToWorld(static_cast<unsigned int>(sc.mx), static_cast<unsigned int>(sc.my), wx, wy);
          eff_start.pose.position.x = wx;
          eff_start.pose.position.y = wy;
        }
        geometry_msgs::msg::PoseStamped eff_goal = goal;
        if (!gc.chain.empty()) {
          double wx = 0.0, wy = 0.0;
          costmap->mapToWorld(static_cast<unsigned int>(gc.mx), static_cast<unsigned int>(gc.my), wx, wy);
          eff_goal.pose.position.x = wx;
          eff_goal.pose.position.y = wy;
        }

        nav_msgs::msg::Path plan;
        try {
          plan = nav2_theta_star_planner::ThetaStarPlanner::createPlan(
            eff_start, eff_goal, cancel_checker);
        } catch (const nav2_core::PlannerCancelled &) {
          throw;
        } catch (const nav2_core::PlannerException &) {
          continue;
        }

        if (plan.poses.empty()) {
          continue;
        }

        const double res = costmap->getResolution();
        if (!sc.chain.empty()) {
          std::vector<geometry_msgs::msg::PoseStamped> prefix;
          buildChainPoses(costmap, start, sc.chain, plan.header, res, /*reverse=*/false, prefix);
          if (!prefix.empty()) {
            // Avoid duplicating the junction pose if very close to plan.poses.front()
            const auto & a = prefix.back().pose.position;
            const auto & b = plan.poses.front().pose.position;
            if (std::hypot(a.x - b.x, a.y - b.y) < res * 0.35) {
              prefix.pop_back();
            }
            plan.poses.insert(plan.poses.begin(), prefix.begin(), prefix.end());
          }
        }
        if (!gc.chain.empty()) {
          std::vector<geometry_msgs::msg::PoseStamped> suffix;
          buildChainPoses(costmap, goal, gc.chain, plan.header, res, /*reverse=*/true, suffix);
          if (!suffix.empty()) {
            const auto & a = plan.poses.back().pose.position;
            const auto & b = suffix.front().pose.position;
            if (std::hypot(a.x - b.x, a.y - b.y) < res * 0.35) {
              plan.poses.pop_back();
            }
            plan.poses.insert(plan.poses.end(), suffix.begin(), suffix.end());
          }
        }

        RCLCPP_INFO(
          logger_,
          "ThetaStar escape succeeded: start_cost=%u (%d,%d)->(%d,%d), goal_cost=%u (%d,%d)->(%d,%d), poses=%zu",
          static_cast<unsigned>(start_cost), sx, sy, sc.mx, sc.my,
          static_cast<unsigned>(goal_cost), gx, gy, gc.mx, gc.my,
          plan.poses.size());
        return plan;
      }
    }

    throw nav2_core::NoValidPathCouldBeFound(
      "ThetaStarPlanner could not generate path after start/goal neighborhood escape");
  }

private:
  struct EscapeCandidate
  {
    int mx{0};
    int my{0};
    std::vector<std::pair<int, int>> chain;  // from origin cell -> (mx, my)
  };

  inline bool isThetaSafe(const nav2_costmap_2d::Costmap2D * costmap, int mx, int my) const
  {
    const int size_x = static_cast<int>(costmap->getSizeInCellsX());
    const int size_y = static_cast<int>(costmap->getSizeInCellsY());
    if (mx < 0 || my < 0 || mx >= size_x || my >= size_y) {
      return false;
    }
    const unsigned char c = costmap->getCost(
      static_cast<unsigned int>(mx), static_cast<unsigned int>(my));
    if (c == nav2_costmap_2d::NO_INFORMATION) {
      return planner_->allow_unknown_;
    }
    // Matches ThetaStar::isSafe(cx, cy, cost) which checks 26 + 0.9 * c <= 252 (i.e. c <= 251).
    return (26.0 + 0.9 * static_cast<double>(c)) <= 252.0;
  }

  std::vector<EscapeCandidate> runLocalEscapeDijkstra(
    const nav2_costmap_2d::Costmap2D * costmap,
    int ox, int oy, double radius_m, bool allow_lethal) const
  {
    const int size_x = static_cast<int>(costmap->getSizeInCellsX());
    const int size_y = static_cast<int>(costmap->getSizeInCellsY());
    const double res = std::max(1e-3, costmap->getResolution());
    const int r_cells = std::max(1, static_cast<int>(std::ceil(radius_m / res)));
    const int r2 = r_cells * r_cells;

    const int x0 = std::max(0, ox - r_cells);
    const int y0 = std::max(0, oy - r_cells);
    const int x1 = std::min(size_x - 1, ox + r_cells);
    const int y1 = std::min(size_y - 1, oy + r_cells);
    const int w = x1 - x0 + 1;
    const int h = y1 - y0 + 1;
    const int total = w * h;

    auto toIdx = [&](int mx, int my) -> int {return (my - y0) * w + (mx - x0);};

    const unsigned char ocost = costmap->getCost(
      static_cast<unsigned int>(ox), static_cast<unsigned int>(oy));
    if (!allow_lethal && ocost == nav2_costmap_2d::LETHAL_OBSTACLE) {
      return {};
    }

    std::vector<double> dist(total, std::numeric_limits<double>::infinity());
    std::vector<int> parent(total, -1);
    std::vector<uint8_t> claimed(total, 0);

    using Item = std::pair<double, int>;
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> pq;
    const int start_idx = toIdx(ox, oy);
    dist[start_idx] = 0.0;
    pq.push({0.0, start_idx});

    static constexpr int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static constexpr int kDy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    static constexpr double kLen[8] = {
      1.0, 1.0, 1.0, 1.0, 1.41421356, 1.41421356, 1.41421356, 1.41421356};

    std::vector<EscapeCandidate> candidates;
    constexpr size_t kMaxCandidates = 4;

    while (!pq.empty() && candidates.size() < kMaxCandidates) {
      const auto [d, idx] = pq.top();
      pq.pop();
      if (d > dist[idx] + 1e-9) {
        continue;
      }
      const int mx = x0 + (idx % w);
      const int my = y0 + (idx / w);

      if (idx != start_idx && isThetaSafe(costmap, mx, my)) {
        if (!claimed[idx]) {
          // Record this safe cell and reconstruct its local escape chain.
          EscapeCandidate cand;
          cand.mx = mx;
          cand.my = my;
          int cur = idx;
          while (cur >= 0) {
            cand.chain.emplace_back(x0 + (cur % w), y0 + (cur / w));
            if (cur == start_idx) {
              break;
            }
            cur = parent[cur];
          }
          std::reverse(cand.chain.begin(), cand.chain.end());
          candidates.push_back(std::move(cand));

          // Flood-fill mark this local safe connected component so subsequent
          // candidates (if needed) explore distinct free pockets/directions.
          std::queue<int> fq;
          claimed[idx] = 1;
          fq.push(idx);
          while (!fq.empty()) {
            const int fi = fq.front();
            fq.pop();
            const int fmx = x0 + (fi % w);
            const int fmy = y0 + (fi / w);
            for (int k = 0; k < 8; ++k) {
              const int nmx = fmx + kDx[k];
              const int nmy = fmy + kDy[k];
              if (nmx < x0 || nmx > x1 || nmy < y0 || nmy > y1) {
                continue;
              }
              const int ni = toIdx(nmx, nmy);
              if (!claimed[ni] && isThetaSafe(costmap, nmx, nmy)) {
                claimed[ni] = 1;
                fq.push(ni);
              }
            }
          }
        }
        // Do not expand beyond already-safe cells inside this escape search.
        continue;
      }

      for (int k = 0; k < 8; ++k) {
        const int nmx = mx + kDx[k];
        const int nmy = my + kDy[k];
        if (nmx < x0 || nmx > x1 || nmy < y0 || nmy > y1) {
          continue;
        }
        const int ddx = nmx - ox;
        const int ddy = nmy - oy;
        if (ddx * ddx + ddy * ddy > r2) {
          continue;
        }
        const unsigned char nc = costmap->getCost(
          static_cast<unsigned int>(nmx), static_cast<unsigned int>(nmy));
        if (!allow_lethal && nc == nav2_costmap_2d::LETHAL_OBSTACLE) {
          continue;
        }
        // Prevent diagonal corner cutting across two lethal walls.
        if (k >= 4 && !allow_lethal) {
          const unsigned char c1 = costmap->getCost(
            static_cast<unsigned int>(nmx), static_cast<unsigned int>(my));
          const unsigned char c2 = costmap->getCost(
            static_cast<unsigned int>(mx), static_cast<unsigned int>(nmy));
          if (c1 == nav2_costmap_2d::LETHAL_OBSTACLE && c2 == nav2_costmap_2d::LETHAL_OBSTACLE) {
            continue;
          }
        }
        double weight = 1.0;
        if (nc == nav2_costmap_2d::LETHAL_OBSTACLE) {
          weight = 50.0;
        } else if (nc == nav2_costmap_2d::NO_INFORMATION) {
          weight = 2.0;
        } else if (nc >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE || nc >= 252) {
          weight = 1.5;
        } else {
          weight = 1.0 + 0.25 * (static_cast<double>(nc) / 251.0);
        }
        const double nd = d + kLen[k] * weight;
        const int ni = toIdx(nmx, nmy);
        if (nd < dist[ni]) {
          dist[ni] = nd;
          parent[ni] = idx;
          pq.push({nd, ni});
        }
      }
    }
    return candidates;
  }

  std::vector<EscapeCandidate> findEscapeCandidates(
    const nav2_costmap_2d::Costmap2D * costmap,
    int ox, int oy, double radius_m, bool allow_leave_lethal) const
  {
    auto cands = runLocalEscapeDijkstra(costmap, ox, oy, radius_m, /*allow_lethal=*/false);
    if (cands.empty() && allow_leave_lethal) {
      cands = runLocalEscapeDijkstra(costmap, ox, oy, radius_m, /*allow_lethal=*/true);
    }
    return cands;
  }

  static void buildChainPoses(
    const nav2_costmap_2d::Costmap2D * costmap,
    const geometry_msgs::msg::PoseStamped & exact_endpoint,
    const std::vector<std::pair<int, int>> & chain,
    const std_msgs::msg::Header & header,
    double res,
    bool reverse,
    std::vector<geometry_msgs::msg::PoseStamped> & out)
  {
    out.clear();
    if (chain.empty()) {
      return;
    }
    std::vector<std::pair<double, double>> pts;
    pts.reserve(chain.size() + 1);
    if (!reverse) {
      pts.emplace_back(exact_endpoint.pose.position.x, exact_endpoint.pose.position.y);
      for (size_t i = 1; i < chain.size(); ++i) {
        double wx = 0.0, wy = 0.0;
        costmap->mapToWorld(
          static_cast<unsigned int>(chain[i].first),
          static_cast<unsigned int>(chain[i].second), wx, wy);
        pts.emplace_back(wx, wy);
      }
    } else {
      for (size_t i = chain.size(); i-- > 1; ) {
        double wx = 0.0, wy = 0.0;
        costmap->mapToWorld(
          static_cast<unsigned int>(chain[i].first),
          static_cast<unsigned int>(chain[i].second), wx, wy);
        pts.emplace_back(wx, wy);
      }
      pts.emplace_back(exact_endpoint.pose.position.x, exact_endpoint.pose.position.y);
    }

    for (size_t i = 0; i < pts.size(); ++i) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = header;
      ps.pose.position.x = pts[i].first;
      ps.pose.position.y = pts[i].second;
      ps.pose.position.z = exact_endpoint.pose.position.z;
      ps.pose.orientation = exact_endpoint.pose.orientation;
      if (i + 1 < pts.size()) {
        const double dx = pts[i + 1].first - pts[i].first;
        const double dy = pts[i + 1].second - pts[i].second;
        const double seg = std::hypot(dx, dy);
        if (seg > 1e-4) {
          const int steps = std::max(1, static_cast<int>(std::ceil(seg / std::max(0.05, res))));
          for (int k = 0; k < steps; ++k) {
            if (!out.empty() && k == 0) {
              continue;
            }
            const double u = static_cast<double>(k) / static_cast<double>(steps);
            geometry_msgs::msg::PoseStamped interp = ps;
            interp.pose.position.x = pts[i].first + u * dx;
            interp.pose.position.y = pts[i].second + u * dy;
            out.push_back(interp);
          }
        }
      } else {
        out.push_back(ps);
      }
    }
  }

  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  double start_escape_radius_m_{1.0};
  double goal_escape_radius_m_{0.6};
};

}  // namespace outdoor_navigation

PLUGINLIB_EXPORT_CLASS(outdoor_navigation::ThetaStarPlanner, nav2_core::GlobalPlanner)
