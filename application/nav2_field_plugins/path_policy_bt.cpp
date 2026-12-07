
#include "obstacle_recovery.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>
#include "behaviortree_cpp/bt_factory.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav2_msgs/msg/costmap_update.hpp"
#include "nav2_msgs/srv/is_path_valid.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"

namespace outdoor_navigation
{
class CanReusePath : public BT::ConditionNode
{
  using ComputePath = nav2_msgs::action::ComputePathToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<ComputePath>;
  using Clock = std::chrono::steady_clock;

public:
  CanReusePath(const std::string & name, const BT::NodeConfiguration & config)
  : BT::ConditionNode(name, config)
  {
    node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    tf_ = config.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
    client_ = node_->create_client<nav2_msgs::srv::IsPathValid>("is_path_valid");
    events_ = node_->create_publisher<std_msgs::msg::String>("/navigation/path_decision", 20);
    probe_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    probe_exec_.add_callback_group(probe_group_, node_->get_node_base_interface());
    probe_client_ = rclcpp_action::create_client<ComputePath>(node_, "compute_path_to_pose", probe_group_);

    // Dedicated callback group for global_costmap/costmap_raw (+ updates) so path
    // reuse validation checks explicit obstacle costs (253/254 ONLY) without
    // treating UNKNOWN (255) as blocked.
    costmap_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    costmap_exec_.add_callback_group(costmap_group_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.callback_group = costmap_group_;
    costmap_sub_ = node_->create_subscription<nav2_msgs::msg::Costmap>(
      "global_costmap/costmap_raw",
      rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
      [this](const nav2_msgs::msg::Costmap::SharedPtr msg) {
        onCostmap(msg);
      },
      sub_opts);
    costmap_update_sub_ = node_->create_subscription<nav2_msgs::msg::CostmapUpdate>(
      "global_costmap/costmap_raw_updates",
      rclcpp::QoS(rclcpp::KeepLast(200)).reliable(),
      [this](const nav2_msgs::msg::CostmapUpdate::SharedPtr msg) {
        onCostmapUpdate(msg);
      },
      sub_opts);
    // Continuously drain global_costmap updates in a lightweight background thread
    // using spin_all() so idle periods between tasks never build up stale FIFO lag
    // or overflow the incremental CostmapUpdate queue.
    costmap_thread_ = std::thread([this]() {
      while (!costmap_stop_.load(std::memory_order_relaxed) && rclcpp::ok()) {
        costmap_exec_.spin_all(std::chrono::milliseconds(20));
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
    });
  }

  ~CanReusePath() override
  {
    costmap_stop_.store(true, std::memory_order_relaxed);
    costmap_exec_.cancel();
    if (costmap_thread_.joinable()) {
      costmap_thread_.join();
    }
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("path"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::InputPort<bool>("force_replan", false, "Force a fresh plan after controller failure"),
      BT::InputPort<unsigned>("server_timeout", 1000, "Path validation timeout in milliseconds"),
      BT::InputPort<std::string>("base_frame", "nav_base", "Robot base frame"),
      BT::InputPort<double>("shortcut_period_s", 4.0, "Seconds between background shortcut probes"),
      BT::InputPort<double>("shortcut_min_savings_m", 2.0, "Minimum meters saved to switch to shortcut"),
      BT::InputPort<double>("shortcut_min_ratio", 0.15, "Minimum fractional savings to switch to shortcut"),
      BT::InputPort<int>("shortcut_confirm_count", 2, "Consecutive confirmations before switching"),
      BT::InputPort<double>("skip_start_distance_m", 0.45, "Skip immediate forward distance near body for local avoidance"),
      BT::InputPort<double>("validation_horizon_m", 20.0, "Max forward distance to validate path"),
      BT::InputPort<double>("blocked_replan_cooldown_s", 1.5, "Min seconds between consecutive path_blocked replans"),
      BT::OutputPort<bool>("goal_changed", "Whether the incoming goal changed on this tick")
    };
  }

  BT::NodeStatus tick() override
  {

    geometry_msgs::msg::PoseStamped goal;
    if (!getInput("goal", goal)) {throw BT::RuntimeError("CanReusePath requires goal");}
    nav_msgs::msg::Path path;
    getInput("path", path);
    bool forced = false;
    getInput("force_replan", forced);
    const bool changed = !have_goal_ || goal.header.frame_id != goal_.header.frame_id ||
      goal.pose != goal_.pose || goal.header.stamp != goal_.header.stamp;
    goal_ = goal;
    have_goal_ = true;
    setOutput("goal_changed", changed);
    if (changed) {resetProbe(); last_blocked_replan_time_ = Clock::now() - std::chrono::seconds(10); return record(false, "goal_changed", path);}
    if (forced) {resetProbe(); last_blocked_replan_time_ = Clock::now() - std::chrono::seconds(10); return record(false, "controller_or_planning_recovery", path);}
    if (path.poses.empty()) {resetProbe(); return record(false, "no_path", path);}

    // 1. Project current robot pose onto active path so obstacles behind the robot
    //    (on already-traversed path segments) NEVER trigger false path_blocked replans.
    std::string base_frame = "nav_base";
    getInput("base_frame", base_frame);
    double rx = 0.0, ry = 0.0, ryaw = 0.0;
    const bool have_pose = lookupRobotPose(path.header.frame_id, base_frame, rx, ry, ryaw);
    size_t nearest_idx = 0;
    if (have_pose && path.poses.size() > 1) {
      double best_d2 = std::numeric_limits<double>::infinity();
      for (size_t i = 0; i < path.poses.size(); ++i) {
        const auto & pt = path.poses[i].pose.position;
        const double d2 = (pt.x - rx) * (pt.x - rx) + (pt.y - ry) * (pt.y - ry);
        if (d2 < best_d2) {best_d2 = d2; nearest_idx = i;}
      }
    }

    const double remaining_len = pathArcLength(path, nearest_idx);

    // Trim validation path to [skip_start_m .. validation_horizon_m] AHEAD of current robot projection.
    double validation_horizon_m = 20.0;
    getInput("validation_horizon_m", validation_horizon_m);
    nav_msgs::msg::Path check_path;
    check_path.header = path.header;
    if (path.poses.size() > 1) {
      double skip_start_m = 0.45;
      getInput("skip_start_distance_m", skip_start_m);
      skip_start_m = std::max(0.0, skip_start_m);
      size_t start_idx = nearest_idx;
      double acc = 0.0;
      while (start_idx + 1 < path.poses.size() && acc < skip_start_m) {
        const auto & a = path.poses[start_idx].pose.position;
        const auto & b = path.poses[start_idx + 1].pose.position;
        acc += std::hypot(b.x - a.x, b.y - a.y);
        ++start_idx;
      }
      size_t end_idx = start_idx;
      double fwd_acc = 0.0;
      while (end_idx + 1 < path.poses.size() && fwd_acc < validation_horizon_m) {
        const auto & a = path.poses[end_idx].pose.position;
        const auto & b = path.poses[end_idx + 1].pose.position;
        fwd_acc += std::hypot(b.x - a.x, b.y - a.y);
        ++end_idx;
      }
      check_path.poses.assign(path.poses.begin() + start_idx, path.poses.begin() + end_idx + 1);
    } else {
      check_path.poses = path.poses;
    }

    // Wait briefly on first tick if the background costmap thread has not yet
    // received the initial transient_local global_costmap/costmap_raw snapshot.
    bool have_cm = false;
    for (int attempt = 0; attempt < 10; ++attempt) {
      {
        std::lock_guard<std::mutex> lock(costmap_mtx_);
        have_cm = have_costmap_;
      }
      if (have_cm) {break;}
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    bool valid = true;
    if (have_cm) {
      // Explicit obstacle check: ONLY cost == 253 (INSCRIBED) or 254 (LETHAL)
      // counts as blocked; UNKNOWN (255) and <= 252 are NOT blocked.
      std::lock_guard<std::mutex> lock(costmap_mtx_);
      valid = !isBlockedInGlobalCostmap(check_path);
    } else {
      // Fallback before first costmap_raw message arrives.
      if (!client_->service_is_ready()) {return record(false, "validation_unavailable", path);}
      auto request = std::make_shared<nav2_msgs::srv::IsPathValid::Request>();
      request->path = check_path;
      auto result = client_->async_send_request(request);
      unsigned timeout = 1000;
      getInput("server_timeout", timeout);
      const auto state = rclcpp::spin_until_future_complete(
        node_, result, std::chrono::milliseconds(timeout));
      if (state != rclcpp::FutureReturnCode::SUCCESS) {
        client_->remove_pending_request(result);
        return record(false, "validation_timeout", path);
      }
      valid = result.get()->is_valid;
    }

    if (!valid) {
      double blocked_cooldown_s = 1.5;
      getInput("blocked_replan_cooldown_s", blocked_cooldown_s);
      const auto now = Clock::now();
      const double since_blocked = std::chrono::duration<double>(now - last_blocked_replan_time_).count();
      if (blocked_cooldown_s > 0.0 && since_blocked < blocked_cooldown_s) {
        return record(true, "path_blocked_cooldown", path);
      }
      last_blocked_replan_time_ = now;
      resetProbe();
      return record(false, "path_blocked", path);
    }

    // 2. Non-blocking background probe for a significantly shorter path (disabled when shortcut_period_s <= 0).
    if (have_pose && checkDynamicShortcut(goal, remaining_len, rx, ry, ryaw)) {
      resetProbe();
      last_switch_time_ = Clock::now();
      return record(false, "better_path_available", path);
    }
    return record(true, "path_valid", path);
  }

private:
  void onCostmap(const nav2_msgs::msg::Costmap::SharedPtr & msg)
  {
    std::lock_guard<std::mutex> lock(costmap_mtx_);
    if (!msg || msg->metadata.size_x == 0 || msg->metadata.size_y == 0) {
      return;
    }
    const size_t expected = static_cast<size_t>(msg->metadata.size_x) * msg->metadata.size_y;
    if (msg->data.size() != expected) {
      return;
    }
    costmap_frame_ = msg->header.frame_id;
    cm_size_x_ = msg->metadata.size_x;
    cm_size_y_ = msg->metadata.size_y;
    cm_resolution_ = static_cast<double>(msg->metadata.resolution);
    cm_origin_x_ = msg->metadata.origin.position.x;
    cm_origin_y_ = msg->metadata.origin.position.y;
    cm_data_ = msg->data;
    have_costmap_ = (cm_resolution_ > 1e-6);
  }

  void onCostmapUpdate(const nav2_msgs::msg::CostmapUpdate::SharedPtr & msg)
  {
    std::lock_guard<std::mutex> lock(costmap_mtx_);
    if (!have_costmap_ || !msg || msg->size_x == 0 || msg->size_y == 0) {
      return;
    }
    if (static_cast<uint64_t>(msg->x) + msg->size_x > cm_size_x_ ||
      static_cast<uint64_t>(msg->y) + msg->size_y > cm_size_y_)
    {
      return;
    }
    if (msg->data.size() != static_cast<size_t>(msg->size_x) * msg->size_y) {
      return;
    }
    for (uint32_t dy = 0; dy < msg->size_y; ++dy) {
      const size_t dst_off = static_cast<size_t>(msg->y + dy) * cm_size_x_ + msg->x;
      const size_t src_off = static_cast<size_t>(dy) * msg->size_x;
      std::copy(
        msg->data.begin() + src_off,
        msg->data.begin() + src_off + msg->size_x,
        cm_data_.begin() + dst_off);
    }
  }

  bool isCellExplicitlyBlocked(double wx, double wy) const
  {
    if (!have_costmap_ || cm_resolution_ <= 1e-6) {
      return false;
    }
    const double fx = (wx - cm_origin_x_) / cm_resolution_;
    const double fy = (wy - cm_origin_y_) / cm_resolution_;
    if (fx < 0.0 || fy < 0.0) {
      return false;
    }
    const uint32_t mx = static_cast<uint32_t>(fx);
    const uint32_t my = static_cast<uint32_t>(fy);
    if (mx >= cm_size_x_ || my >= cm_size_y_) {
      return false;
    }
    const uint8_t c = cm_data_[static_cast<size_t>(my) * cm_size_x_ + mx];
    // Strictly block ONLY on INSCRIBED (253) or LETHAL (254); UNKNOWN (255) is NOT blocked.
    return c == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE ||
           c == nav2_costmap_2d::LETHAL_OBSTACLE;
  }

  bool isBlockedInGlobalCostmap(const nav_msgs::msg::Path & check_path) const
  {
    if (check_path.poses.empty()) {
      return false;
    }
    bool need_tf = !costmap_frame_.empty() &&
      !check_path.header.frame_id.empty() &&
      costmap_frame_ != check_path.header.frame_id;
    tf2::Transform tf_path_to_cm;
    if (need_tf) {
      if (!tf_) {
        return false;
      }
      try {
        const auto tr = tf_->lookupTransform(
          costmap_frame_, check_path.header.frame_id, tf2::TimePointZero).transform;
        tf2::fromMsg(tr, tf_path_to_cm);
      } catch (const tf2::TransformException &) {
        return false;
      }
    }

    auto toWorld = [&](const geometry_msgs::msg::Point & p, double & wx, double & wy) {
      if (!need_tf) {
        wx = p.x;
        wy = p.y;
      } else {
        const tf2::Vector3 v = tf_path_to_cm * tf2::Vector3(p.x, p.y, p.z);
        wx = v.x();
        wy = v.y();
      }
    };

    const double step_m = std::max(0.05, cm_resolution_ * 0.5);
    double prev_x = 0.0, prev_y = 0.0;
    toWorld(check_path.poses.front().pose.position, prev_x, prev_y);
    if (isCellExplicitlyBlocked(prev_x, prev_y)) {
      return true;
    }
    for (size_t i = 1; i < check_path.poses.size(); ++i) {
      double cur_x = 0.0, cur_y = 0.0;
      toWorld(check_path.poses[i].pose.position, cur_x, cur_y);
      const double dx = cur_x - prev_x;
      const double dy = cur_y - prev_y;
      const double seg = std::hypot(dx, dy);
      const int n_steps = std::max(1, static_cast<int>(std::ceil(seg / step_m)));
      for (int s = 1; s <= n_steps; ++s) {
        const double u = static_cast<double>(s) / static_cast<double>(n_steps);
        if (isCellExplicitlyBlocked(prev_x + u * dx, prev_y + u * dy)) {
          return true;
        }
      }
      prev_x = cur_x;
      prev_y = cur_y;
    }
    return false;
  }

  static double normalizeAngle(double a)
  {
    return std::atan2(std::sin(a), std::cos(a));
  }

  static double pathArcLength(const nav_msgs::msg::Path & p, size_t start_idx = 0)
  {
    double len = 0.0;
    for (size_t i = start_idx; i + 1 < p.poses.size(); ++i) {
      const auto & a = p.poses[i].pose.position;
      const auto & b = p.poses[i + 1].pose.position;
      len += std::hypot(b.x - a.x, b.y - a.y);
    }
    return len;
  }

  bool lookupRobotPose(
    const std::string & target_frame, const std::string & base_frame,
    double & x, double & y, double & yaw) const
  {
    if (!tf_ || target_frame.empty()) {return false;}
    try {
      const auto tr = tf_->lookupTransform(target_frame, base_frame, tf2::TimePointZero).transform;
      x = tr.translation.x;
      y = tr.translation.y;
      yaw = tf2::getYaw(tr.rotation);
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

  void resetProbe()
  {
    ++probe_seq_;
    better_streak_ = 0;
    probe_in_flight_ = false;
    probe_result_ready_ = false;
    probe_candidate_.poses.clear();
  }

  bool checkDynamicShortcut(
    const geometry_msgs::msg::PoseStamped & goal,
    double remaining_len, double rx, double ry, double ryaw)
  {
    probe_exec_.spin_some();
    const auto now = Clock::now();
    double period_s = 4.0, min_savings_m = 2.0, min_ratio = 0.15;
    int confirm_count = 2;
    getInput("shortcut_period_s", period_s);
    if (period_s <= 0.0) {
      return false;
    }
    getInput("shortcut_min_savings_m", min_savings_m);
    getInput("shortcut_min_ratio", min_ratio);
    getInput("shortcut_confirm_count", confirm_count);

    if (probe_result_ready_) {
      probe_result_ready_ = false;
      probe_in_flight_ = false;
      bool is_better = false;
      if (probe_candidate_.poses.size() >= 2 && remaining_len > 4.0) {
        const double cand_len = pathArcLength(probe_candidate_, 0);
        const double saved_m = remaining_len - cand_len;
        bool forward_aligned = false;
        double acc = 0.0;
        for (size_t i = 0; i + 1 < probe_candidate_.poses.size(); ++i) {
          const auto & a = probe_candidate_.poses[i].pose.position;
          const auto & b = probe_candidate_.poses[i + 1].pose.position;
          acc += std::hypot(b.x - a.x, b.y - a.y);
          if (acc >= 0.6) {
            const double dx = b.x - rx;
            const double dy = b.y - ry;
            if (std::hypot(dx, dy) > 0.25) {
              const double cand_yaw = std::atan2(dy, dx);
              forward_aligned = std::abs(normalizeAngle(cand_yaw - ryaw)) < 0.85;
            }
            break;
          }
        }
        if (forward_aligned && saved_m >= min_savings_m && cand_len <= remaining_len * (1.0 - min_ratio)) {
          is_better = true;
          ++better_streak_;
          RCLCPP_INFO(
            node_->get_logger(),
            "Shortcut probe %d/%d: remaining=%.2f m -> candidate=%.2f m (save=%.2f m)",
            better_streak_, confirm_count, remaining_len, cand_len, saved_m);
          if (better_streak_ >= confirm_count) {
            return true;
          }
        }
      }
      if (!is_better) {better_streak_ = 0;}
    }

    if (probe_in_flight_ && std::chrono::duration<double>(now - last_probe_time_).count() > 5.0) {
      probe_in_flight_ = false;
    }

    const double since_probe = std::chrono::duration<double>(now - last_probe_time_).count();
    const double since_switch = std::chrono::duration<double>(now - last_switch_time_).count();
    const double active_period = (better_streak_ > 0) ? std::min(period_s, 2.0) : period_s;
    if (!probe_in_flight_ && remaining_len > 4.0 &&
        since_probe >= active_period && since_switch >= 8.0 &&
        probe_client_->action_server_is_ready())
    {
      ComputePath::Goal req;
      req.goal = goal;
      req.planner_id = "GridBased";
      req.use_start = false;
      auto opts = rclcpp_action::Client<ComputePath>::SendGoalOptions();
      const uint64_t seq = ++probe_seq_;
      opts.result_callback = [this, seq](const GoalHandle::WrappedResult & res) {
        if (seq != probe_seq_) {return;}
        if (res.code == rclcpp_action::ResultCode::SUCCEEDED && res.result && !res.result->path.poses.empty()) {
          probe_candidate_ = res.result->path;
        } else {
          probe_candidate_.poses.clear();
        }
        probe_result_ready_ = true;
      };
      opts.goal_response_callback = [this, seq](const GoalHandle::SharedPtr & handle) {
        if (seq != probe_seq_) {return;}
        if (!handle) {
          probe_candidate_.poses.clear();
          probe_result_ready_ = true;
        }
      };
      probe_in_flight_ = true;
      probe_result_ready_ = false;
      last_probe_time_ = now;
      probe_client_->async_send_goal(req, opts);
    }
    return false;
  }

  BT::NodeStatus record(bool reuse, const char * reason, const nav_msgs::msg::Path & path)
  {
    std::ostringstream out;
    out << "{\"decision\":\"" << (reuse ? "retain" : "replan")
        << "\",\"reason\":\"" << reason << "\",\"path_sec\":" << path.header.stamp.sec
        << ",\"path_nanosec\":" << path.header.stamp.nanosec
        << ",\"path_points\":" << path.poses.size() << "}";
    std_msgs::msg::String event;event.data = out.str();events_->publish(event);
    if (!reuse || event.data != last_event_) {
      RCLCPP_INFO(node_->get_logger(), "Route decision: %s", event.data.c_str());
    }
    last_event_ = event.data;
    return reuse ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::Client<nav2_msgs::srv::IsPathValid>::SharedPtr client_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr events_;
  rclcpp::CallbackGroup::SharedPtr probe_group_;
  rclcpp::executors::SingleThreadedExecutor probe_exec_;
  rclcpp_action::Client<ComputePath>::SharedPtr probe_client_;

  rclcpp::CallbackGroup::SharedPtr costmap_group_;
  rclcpp::executors::SingleThreadedExecutor costmap_exec_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr costmap_sub_;
  rclcpp::Subscription<nav2_msgs::msg::CostmapUpdate>::SharedPtr costmap_update_sub_;
  std::string costmap_frame_;
  uint32_t cm_size_x_{0};
  uint32_t cm_size_y_{0};
  double cm_resolution_{0.0};
  double cm_origin_x_{0.0};
  double cm_origin_y_{0.0};
  std::vector<uint8_t> cm_data_;
  bool have_costmap_{false};
  mutable std::mutex costmap_mtx_;
  std::atomic<bool> costmap_stop_{false};
  std::thread costmap_thread_;

  geometry_msgs::msg::PoseStamped goal_;
  bool have_goal_{false};
  std::string last_event_;
  bool probe_in_flight_{false};
  bool probe_result_ready_{false};
  uint64_t probe_seq_{0};
  int better_streak_{0};
  nav_msgs::msg::Path probe_candidate_;
  Clock::time_point last_probe_time_{Clock::now() - std::chrono::seconds(10)};
  Clock::time_point last_switch_time_{Clock::now() - std::chrono::seconds(20)};
  Clock::time_point last_blocked_replan_time_{Clock::now() - std::chrono::seconds(10)};
};
class ReportPhase : public BT::SyncActionNode {
public:
  ReportPhase(const std::string &n,const BT::NodeConfiguration &c):BT::SyncActionNode(n,c){
    node_=c.blackboard->get<rclcpp::Node::SharedPtr>("node");
    pub_=node_->create_publisher<std_msgs::msg::String>("/navigation/execution",20);
  }
  static BT::PortsList providedPorts(){return {BT::InputPort<std::string>("phase"),BT::InputPort<geometry_msgs::msg::PoseStamped>("goal")};}
  BT::NodeStatus tick() override {
    geometry_msgs::msg::PoseStamped goal;getInput("goal",goal);
    std::string phase;getInput("phase",phase);
    std::ostringstream out;out<<"{\"phase\":\""<<phase<<"\",\"goal_sec\":"<<goal.header.stamp.sec
      <<",\"goal_nanosec\":"<<goal.header.stamp.nanosec<<"}";
    std_msgs::msg::String m;m.data=out.str();pub_->publish(m);return BT::NodeStatus::SUCCESS;
  }
private:
  rclcpp::Node::SharedPtr node_;rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
};
}
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<outdoor_navigation::ObstacleRecovery>("ObstacleRecovery");
  factory.registerNodeType<outdoor_navigation::ReportPhase>("ReportPhase");
  factory.registerNodeType<outdoor_navigation::CanReusePath>("CanReusePath");
}
