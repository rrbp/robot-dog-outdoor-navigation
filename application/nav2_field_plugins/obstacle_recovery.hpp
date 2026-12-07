#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "behaviortree_cpp/control_node.h"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav2_msgs/action/smooth_path.hpp"
#include "nav2_msgs/srv/get_costmap.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/header.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"

namespace outdoor_navigation
{
// Only wait indefinitely when new occupied cells on a previously accepted route
// can be distinguished from the saved map. Navigation faults keep their codes.
class ObstacleRecovery : public BT::ControlNode
{
  using Grid = nav2_msgs::msg::Costmap;
  using StaticGrid = nav_msgs::msg::OccupancyGrid;
  using Foot = geometry_msgs::msg::PolygonStamped;
  using Goal = geometry_msgs::msg::PoseStamped;
  using Path = nav_msgs::msg::Path;
  using Clock = std::chrono::steady_clock;
  using GetGrid = nav2_msgs::srv::GetCostmap;
  using Smooth = nav2_msgs::action::SmoothPath::Result;
  using Plan = nav2_msgs::action::ComputePathToPose::Result;
  using Follow = nav2_msgs::action::FollowPath::Result;

public:
  ObstacleRecovery(const std::string & name, const BT::NodeConfig & cfg)
  : BT::ControlNode(name, cfg),
    node_(cfg.blackboard->get<rclcpp::Node::SharedPtr>("node")),
    tf_(cfg.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer"))
  {
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    queue_.add_callback_group(group_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions options;
    options.callback_group = group_;
    static_sub_ = node_->create_subscription<StaticGrid>("/map", rclcpp::QoS(1).transient_local(),
        [this](StaticGrid::ConstSharedPtr m) {static_ = m;}, options);
    for (const std::string scope : {"/local_costmap", "/global_costmap"}) {
      grids_.push_back(node_->create_client<GetGrid>(scope + "/get_costmap", rclcpp::ServicesQoS(),
          group_));
    }
    foot_sub_ = node_->create_subscription<Foot>("/local_costmap/published_footprint",
        rclcpp::QoS(1).best_effort(),
        [this](Foot::ConstSharedPtr m) {foot_ = m;}, options);
    rejected_sub_ = node_->create_subscription<std_msgs::msg::Header>(
      "/navigation/control_rejected_path", rclcpp::QoS(1).reliable(),
      [this](std_msgs::msg::Header::ConstSharedPtr m) {rejected_path_ = m;}, options);
    events_ = node_->create_publisher<std_msgs::msg::String>("/navigation/execution", 20);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<Goal>("goal"), BT::BidirectionalPort<Goal>("committed_goal"),
      BT::InputPort<Path>("path"),
      BT::InputPort<std::string>("base_frame", "nav_base", "Robot navigation frame"),
      BT::BidirectionalPort<uint16_t>("planner_error"),
      BT::BidirectionalPort<uint16_t>("controller_error"),
      BT::BidirectionalPort<uint16_t>("smoother_error"),
      BT::OutputPort<bool>("force_replan"),
      BT::InputPort<double>("max_wait_seconds", 30.0, "Max seconds waiting on obstacle with no progress")};
  }

  void halt() override
  {
    clearEpisode();
    have_goal_ = false;
    BT::ControlNode::halt();
  }

private:
  struct XY { double x, y; };
  struct Pose { double x, y, yaw; };
  static Pose pose(const geometry_msgs::msg::Pose & p)
  {return {p.position.x, p.position.y, tf2::getYaw(p.orientation)};}

  static XY apply(const Pose & p, XY v)
  {
    const double c = std::cos(p.yaw), s = std::sin(p.yaw);
    return {p.x + c * v.x - s * v.y, p.y + s * v.x + c * v.y};
  }
  static Pose inverse(const Pose & p)
  {
    const double c = std::cos(p.yaw), s = std::sin(p.yaw);
    return {-c * p.x - s * p.y, s *p.x - c * p.y, -p.yaw};
  }
  Pose frame(const std::string & target, const std::string & source, const tf2::TimePoint & t)
  {
    if (target == source) {return {0, 0, 0};}
    const auto tr = tf_->lookupTransform(target, source, t).transform;
    return {tr.translation.x, tr.translation.y, tf2::getYaw(tr.rotation)};
  }
  bool staticFree(XY world) const
  {
    const auto & g = static_->info;
    auto p = apply(inverse(pose(g.origin)), world);
    const int x = std::floor(p.x / g.resolution), y = std::floor(p.y / g.resolution);
    return x >= 0 && y >= 0 && x < static_cast<int>(g.width) && y < static_cast<int>(g.height) &&
           static_->data[static_cast<size_t>(y) * g.width + x] == 0;
  }
  struct Body {double minx, maxx, miny, maxy, radius;};
  bool touchesNewObstacle(
    const Grid & grid, const Pose & grid_to_map, const Pose & body, const Body & box, bool include_saved)
  {
    const auto & m = grid.metadata;
    const double r = m.resolution, radius = box.radius + r;
    const double ox = m.origin.position.x, oy = m.origin.position.y;
    const int x0 = std::max(0, static_cast<int>(std::floor((body.x - radius - ox) / r)));
    const int x1 = std::min(static_cast<int>(m.size_x) - 1,
        static_cast<int>(std::floor((body.x + radius - ox) / r)));
    const int y0 = std::max(0, static_cast<int>(std::floor((body.y - radius - oy) / r)));
    const int y1 = std::min(static_cast<int>(m.size_y) - 1,
        static_cast<int>(std::floor((body.y + radius - oy) / r)));
    const double c = std::cos(body.yaw), s = std::sin(body.yaw);
    const double hx = (box.maxx - box.minx) / 2., hy = (box.maxy - box.miny) / 2.;
    const XY center = apply(body, {(box.minx + box.maxx) / 2., (box.miny + box.maxy) / 2.});
    const double margin = r / 2. * (std::abs(c) + std::abs(s));
    for(int y = y0; y <= y1; ++y) {
      for(int x = x0; x <= x1; ++x) {
        if(grid.data[static_cast<size_t>(y) * m.size_x + x] != 254) {continue;}
        const XY cell{ox + (x + .5) * r, oy + (y + .5) * r};
        const double dx = cell.x - center.x, dy = cell.y - center.y;
        if(std::abs(dx) > hx * std::abs(c) + hy * std::abs(s) + r / 2. ||
          std::abs(dy) > hx * std::abs(s) + hy * std::abs(c) + r / 2. ||
          std::abs(c * dx + s * dy) > hx + margin || std::abs(-s * dx + c * dy) > hy + margin)
        {
          continue;
        }
        const auto world=apply(grid_to_map,cell);
        if(include_saved || staticFree(world)) {candidate_witness_=world;return true;}
      }
    }
    return false;
  }

  // A saved path with the same goal supplies the remaining route; include the
  // current footprint and all in-place rotations at its first nearest point.
  enum class Evidence { BLOCKED, CLEAR, UNAVAILABLE };
  Evidence dynamicBlock(const Path & path, const std::string & base, bool controller_only, bool include_saved=false)
  {
    queue_.spin_some();
    if(!static_ || !foot_ || path.poses.empty() ||
      static_->header.frame_id != path.header.frame_id)
    {
      RCLCPP_WARN(node_->get_logger(),
          "Obstacle classification unavailable: saved map=%d, footprint=%d, path points=%zu",
          bool(static_), bool(foot_), path.poses.size());
      return Evidence::UNAVAILABLE;
    }
    try {
      const auto body = frame(path.header.frame_id, base, tf2::TimePointZero);
      const auto foot_to_body = frame(base, foot_->header.frame_id,
          tf2_ros::fromMsg(foot_->header.stamp));
      Body box{1e9, -1e9, 1e9, -1e9, 0};
      for(const auto & p:foot_->polygon.points) {
        auto v = apply(foot_to_body, {p.x, p.y});
        box.minx = std::min(box.minx, v.x);
        box.maxx = std::max(box.maxx, v.x);
        box.miny = std::min(box.miny, v.y);
        box.maxy = std::max(box.maxy, v.y);
        box.radius = std::max(box.radius, std::hypot(v.x, v.y));
      }
      if(box.radius <= 0 || foot_->polygon.points.size() != 4) {return Evidence::UNAVAILABLE;}
      size_t start = 0;
      double nearest = std::numeric_limits<double>::infinity();
      for(size_t i = 0; i < path.poses.size(); ++i) {
        const auto & p = path.poses[i].pose.position;
        double d = std::hypot(p.x - body.x, p.y - body.y);
        if(d < nearest) {
          nearest = d;
          start = i;
        }
      }
      bool checked_local = false, checked_global = false;
      for (const auto & client : grids_) {
        if (!client->service_is_ready()) {continue;}
        auto future = client->async_send_request(std::make_shared<GetGrid::Request>());
        if (queue_.spin_until_future_complete(future, std::chrono::milliseconds(250)) !=
          rclcpp::FutureReturnCode::SUCCESS)
        {
          client->remove_pending_request(future);
          continue;
        }
        const auto response = future.get();
        const auto * grid = &response->map;
        if(grid->metadata.resolution <= 0.) {continue;}
        const auto age = (node_->now() - rclcpp::Time(grid->header.stamp)).seconds();
        if(age < 0 || age > 5.) {continue;}
        Pose g_to_m;
        try {
          g_to_m = frame(path.header.frame_id, grid->header.frame_id, tf2::TimePointZero);
        } catch (const tf2::TransformException &) {
          continue;
        }
        if (client == grids_.front()) {checked_local = true;} else {checked_global = true;}
        const auto m_to_g = inverse(g_to_m);
        auto contact = [&](const Pose & p) {
            const auto xy = apply(m_to_g, {p.x, p.y});
            return touchesNewObstacle(*grid, g_to_m, {xy.x, xy.y, p.yaw + m_to_g.yaw}, box, include_saved);
          };
        if(contact(body)) {return Evidence::BLOCKED;}
        if(include_saved) {continue;}  // START_OCCUPIED is about the current body only.
        // A controller rejection is local. A distant obstacle on the same long route
        // cannot explain it. Validate the full remaining path only for planner failures.
        double length = 0;
        Pose previous = body;
        for(size_t i = start; i < path.poses.size(); ++i) {
          const auto candidate = pose(path.poses[i].pose);
          const double distance = std::hypot(candidate.x - previous.x, candidate.y - previous.y);
          length += distance;
          if (controller_only && length > 2.0) {break;}
          // Lattice poses are already densely sampled. Also cover the rotation from the
          // measured heading into the first retained pose, including its swept corners.
          if (i == start && distance < 0.5) {
            const double turn = std::remainder(candidate.yaw - previous.yaw, 2. * std::acos(-1.));
            const int samples = std::max(1, int(std::ceil((distance + std::abs(turn) * box.radius) /
                (grid->metadata.resolution * .5))));
            for (int k = 1; k < samples; ++k) {
              const double f = static_cast<double>(k) / samples;
              if (contact({previous.x + f * (candidate.x - previous.x),
                  previous.y + f * (candidate.y - previous.y),
                  previous.yaw + f * turn})) {return Evidence::BLOCKED;}
            }
          }
          if(contact(candidate)) {return Evidence::BLOCKED;}
          previous = candidate;
        }
      }
      return checked_local && checked_global ? Evidence::CLEAR : Evidence::UNAVAILABLE;
    } catch(const tf2::TransformException & ex) {
      RCLCPP_WARN(node_->get_logger(), "Obstacle classification transform unavailable: %s",
          ex.what());
      return Evidence::UNAVAILABLE;
    }
  }
  // The local obstacle layer may update before the global planner's layer.
  // Compare real occupied cells at the same fixed position. Allow at most one
  // extra plan when new map evidence arrives after an early candidate was rejected.
  std::optional<std::vector<uint8_t>> globalPatch(const std::string & map_frame)
  {
    auto & client = grids_.back();
    if (!client->service_is_ready()) {return std::nullopt;}
    auto future = client->async_send_request(std::make_shared<GetGrid::Request>());
    if (queue_.spin_until_future_complete(future, std::chrono::milliseconds(50)) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      client->remove_pending_request(future);
      return std::nullopt;
    }
    const auto response = future.get();
    const auto & grid = response->map;
    const auto & m = grid.metadata;
    if (grid.header.frame_id != map_frame || m.resolution <= 0.0) {return std::nullopt;}
    const auto cx = int(std::floor((last_x_-m.origin.position.x)/m.resolution));
    const auto cy = int(std::floor((last_y_-m.origin.position.y)/m.resolution));
    const int radius = int(std::ceil(2.0/m.resolution));
    std::vector<uint8_t> occupied;
    occupied.reserve((2*radius+1)*(2*radius+1));
    for (int dy=-radius; dy<=radius; ++dy) {
      for (int dx=-radius; dx<=radius; ++dx) {
        const int x=cx+dx, y=cy+dy;
        const bool outside=x<0 || y<0 || x>=int(m.size_x) || y>=int(m.size_y);
        occupied.push_back(outside || grid.data[size_t(y)*m.size_x+x]>=254);
      }
    }
    return occupied;
  }

  bool globalObstacleGeometryChanged()
  {
    if (!early_patch_) {return false;}
    auto current=globalPatch(goal_.header.frame_id);
    if (!current || *current==*early_patch_) {return false;}
    early_patch_.reset();
    RCLCPP_INFO(node_->get_logger(),
      "Retry early candidate once: nearby global obstacle cells changed while braking");
    return true;
  }

  bool allowImmediateReplan(const Path & path, const std::string & base)
  {
    const auto current = frame(path.header.frame_id, base, tf2::TimePointZero);
    if (retried_ && std::hypot(current.x - last_x_, current.y - last_y_) < 0.5) {
      return false;
    }
    last_x_ = current.x;
    last_y_ = current.y;
    retried_ = true;
    confirmed_block_ = false;
    missing_evidence_once_ = false;
    return true;
  }

  void checkControllerRejection(const Goal & goal)
  {
    auto signal = std::move(rejected_path_);
    if (!signal) {return;}
    Goal committed;
    Path path;
    std::string base;
    getInput("base_frame", base);
    if (!getInput("committed_goal", committed) || committed != goal ||
        !getInput("path", path) || path.header != *signal) {return;}
    try {
      if (!allowImmediateReplan(path, base)) {return;}
    } catch (const tf2::TransformException &) {
      // Existing FollowPath error handling reports its actual TF result.
      return;
    }
    RCLCPP_INFO(node_->get_logger(), "Replan during braking: local controller rejected the active path (replan first, no premature backup)");
    early_patch_=globalPatch(path.header.frame_id);
    haltChild(0);
    clearErrors();
    setOutput("force_replan", true);
  }

  void clearEpisode()
  {
    escaping_=false;early_escape_=false;saved_attempt_=false; escape_anchor_.reset();paid_back_distance_=0.;witness_.reset();candidate_witness_.reset();
    early_patch_.reset();
    rejected_path_.reset();
    retried_ = false;
    waiting_ = false;
    confirmed_block_ = false;
    missing_evidence_once_ = false;
    block_timer_active_ = false;
    block_retry_count_ = 0;
  }
  void clearErrors()
  {
    setOutput("planner_error", uint16_t(0));
    setOutput("controller_error", uint16_t(0));
    setOutput("smoother_error", uint16_t(0));
  }
  uint16_t code(const char * key)
  {
    uint16_t v = 0;
    getInput(key, v);
    return v;
  }
  BT::NodeStatus finish(BT::NodeStatus status)
  {
    clearEpisode();
    have_goal_ = false;
    return status;
  }
  bool canEscape(const std::string &base)
  {
    if (childrenCount()!=2 || !candidate_witness_) return false;
    try {
      attempt_start_=frame(goal_.header.frame_id,base,tf2::TimePointZero);
      if(!escape_anchor_)return true;
      // Once normal following has regained the distance spent backing away,
      // another recovery cannot ratchet the robot continually backwards.
      const auto delta=apply(inverse(*escape_anchor_),{attempt_start_.x,attempt_start_.y});
      if(delta.x>=paid_back_distance_)return true;
      // Also release without any travel if the original blockage disappeared.
      // Use both maps to avoid rearming on a single noisy local voxel.
      if(!witness_)return false;
      for (auto &client:grids_){
        if(!client->service_is_ready())return false;
        auto f=client->async_send_request(std::make_shared<GetGrid::Request>());
        if(queue_.spin_until_future_complete(f,std::chrono::milliseconds(100))!=rclcpp::FutureReturnCode::SUCCESS){
          client->remove_pending_request(f);return false;
        }
        auto result=f.get();auto &g=result->map;auto &m=g.metadata;
        if(m.resolution<=0 || g.data.size()!=size_t(m.size_x)*m.size_y)return false;
        auto pt=apply(frame(g.header.frame_id,goal_.header.frame_id,tf2::TimePointZero),*witness_);
        int x=std::floor((pt.x-m.origin.position.x)/m.resolution);
        int y=std::floor((pt.y-m.origin.position.y)/m.resolution);
        for(int j=y-1;j<=y+1;++j)for(int i=x-1;i<=x+1;++i){
          if(i>=0 && j>=0 && i<int(m.size_x) && j<int(m.size_y) && g.data[size_t(j)*m.size_x+i]>=254)
            return false;
        }
      }
      return true;
    } catch(const tf2::TransformException &) {return false;}
  }

  void report(const char *phase)
  {
    std::ostringstream out;
    out<<"{\"phase\":\""<<phase<<"\",\"goal_sec\":"<<goal_.header.stamp.sec
       <<",\"goal_nanosec\":"<<goal_.header.stamp.nanosec<<"}";
    std_msgs::msg::String message;message.data=out.str();events_->publish(message);
  }

  BT::NodeStatus tickEscape()
  {
    const auto status=children_nodes_[1]->executeTick();
    if(status==BT::NodeStatus::RUNNING)return status;
    haltChild(1);
    escaping_=false;
    setOutput("force_replan",true);
    clearErrors();
    std::string base;getInput("base_frame",base);
    try {
      const auto end=frame(goal_.header.frame_id,base,tf2::TimePointZero);
      const auto travel=apply(inverse(attempt_start_),{end.x,end.y});
      // Include partially executed escapes aborted by a new obstacle.
      if(status==BT::NodeStatus::SUCCESS || std::hypot(travel.x,travel.y)>.01){
        escape_anchor_=end;witness_=candidate_witness_;
        paid_back_distance_=std::max(.01,-travel.x);
      }
    } catch(const tf2::TransformException &) {return finish(BT::NodeStatus::FAILURE);}
    if(saved_attempt_ && status!=BT::NodeStatus::SUCCESS){
      setOutput("planner_error",uint16_t(Plan::START_OCCUPIED));
      return finish(BT::NodeStatus::FAILURE);
    }
    saved_attempt_=false;
    if(status==BT::NodeStatus::SUCCESS || early_escape_){
      // A rejected early maneuver still allows the normal immediate alternative plan.
      report("PLANNING");
    }else{
      waiting_=true;retry_at_=Clock::now()+std::chrono::seconds(3);
      early_patch_.reset();report("WAITING_OBSTACLE");
    }
    early_escape_=false;
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus tick() override
  {
    queue_.spin_some();
    Goal goal;
    getInput("goal", goal);
    if(!have_goal_ || goal != goal_) {
      resetChildren();
      clearEpisode();
      clearErrors();
      goal_ = goal;
      have_goal_ = true;
      setOutput("committed_goal", Goal{});
      setOutput("force_replan", true);
    }
    setStatus(BT::NodeStatus::RUNNING);
    const auto now = Clock::now();
    if(waiting_) {
      if (now < retry_at_) {
        if (!early_patch_ || now < next_map_check_) {return BT::NodeStatus::RUNNING;}
        next_map_check_=now+std::chrono::milliseconds(300);
        if (!globalObstacleGeometryChanged()) {return BT::NodeStatus::RUNNING;}
      }
      early_patch_.reset();
      waiting_ = false;
      clearErrors();
    }
    if(escaping_)return tickEscape();
    checkControllerRejection(goal);
    if(escaping_)return tickEscape();
    const auto status = children_nodes_[0]->executeTick();
    if(status == BT::NodeStatus::RUNNING) {return status;}
    haltChild(0);
    if(status != BT::NodeStatus::FAILURE) {return finish(status);}

    Goal committed;
    Path path;
    const bool has_path=getInput("committed_goal", committed) && committed==goal &&
      getInput("path",path) && !path.poses.empty();
    if(!has_path){
      if(code("planner_error")!=Plan::START_OCCUPIED)return finish(status);
      std::string base;getInput("base_frame",base);
      try {
        const auto current=frame(goal.header.frame_id,base,tf2::TimePointZero);
        auto here=goal;here.pose.position.x=current.x;here.pose.position.y=current.y;
        tf2::Quaternion rotation;rotation.setRPY(0,0,current.yaw);
        here.pose.orientation=tf2::toMsg(rotation);
        path.header=goal.header;path.poses={here};
      }catch(const tf2::TransformException&){return finish(status);}
    }
    const auto plan = code("planner_error"), follow = code("controller_error"),
      smoother = code("smoother_error");
    RCLCPP_INFO(node_->get_logger(), "Route recovery: planner=%u controller=%u smoother=%u", plan,
        follow, smoother);
    const bool plan_collision = plan == Plan::NO_VALID_PATH || plan == Plan::START_OCCUPIED ||
      plan == Plan::GOAL_OCCUPIED;
    const bool smooth_collision = smoother == Smooth::SMOOTHED_PATH_IN_COLLISION;
    const bool geometric = plan_collision || smooth_collision;
    bool motion = follow == Follow::NO_VALID_CONTROL || follow == Follow::PATIENCE_EXCEEDED ||
      follow == Follow::FAILED_TO_MAKE_PROGRESS || follow == Follow::INVALID_PATH;
    if((smoother != 0 && !smooth_collision) || (plan != 0 && !plan_collision) ||
      (follow != 0 && !motion) || (!geometric && !motion)) {return finish(status);}

    std::string base;
    getInput("base_frame", base);
    // A controller failure gets one immediate fresh plan after actual travel.
    // Repeated rejection of a replacement does not spin the planner.
    setOutput("force_replan", true);
    if (!geometric && motion) {
      try {
        if (allowImmediateReplan(path, base)) {
          clearErrors();
          return BT::NodeStatus::RUNNING;
        }
      } catch (const tf2::TransformException &) {
        return finish(status);
      }
    }
    if (geometric) {
      // No replacement was found: use the normal three-second retry.
      early_patch_.reset();
    } else if (globalObstacleGeometryChanged()) {
      clearErrors();
      return BT::NodeStatus::RUNNING;
    }
    next_map_check_=now+std::chrono::milliseconds(300);
    const auto evidence = dynamicBlock(path, base, !geometric);
    if(evidence==Evidence::CLEAR && plan==Plan::START_OCCUPIED){
      // A saved wall can touch only the padding. Try one checked departure;
      // if the measured body is blocked, return the original planner failure.
      if(dynamicBlock(path,base,true,true)==Evidence::BLOCKED && canEscape(base)){
        saved_attempt_=true;escaping_=true;report("RECOVERING");return tickEscape();
      }
    }
    if (evidence == Evidence::BLOCKED) {
      confirmed_block_ = true;
      missing_evidence_once_ = false;
    } else if (evidence == Evidence::UNAVAILABLE && confirmed_block_ && !missing_evidence_once_) {
      missing_evidence_once_ = true;
    } else {
      return finish(status);
    }
    retried_ = true;
    try {
      const auto cur = frame(goal.header.frame_id, base, tf2::TimePointZero);
      if (!block_timer_active_ || std::hypot(cur.x - block_start_x_, cur.y - block_start_y_) >= 0.25) {
        block_timer_active_ = true;
        block_started_at_ = now;
        block_start_x_ = cur.x;
        block_start_y_ = cur.y;
        block_retry_count_ = 0;
      }
    } catch (const tf2::TransformException &) {
      if (!block_timer_active_) {
        block_timer_active_ = true;
        block_started_at_ = now;
        block_retry_count_ = 0;
      }
    }
    ++block_retry_count_;
    double max_wait_s = 30.0;
    getInput("max_wait_seconds", max_wait_s);
    const double elapsed_s = std::chrono::duration<double>(now - block_started_at_).count();
    if (max_wait_s > 0.0 && elapsed_s >= max_wait_s) {
      RCLCPP_WARN(node_->get_logger(),
        "Obstacle recovery timed out after %.1fs (%u retries) with no progress; aborting goal",
        elapsed_s, block_retry_count_);
      report("BLOCKED_TIMEOUT");
      return finish(BT::NodeStatus::FAILURE);
    }
    if(evidence==Evidence::BLOCKED && canEscape(base)){
      escaping_=true;report("RECOVERING");return tickEscape();
    }
    waiting_ = true;
    retry_at_ = now + std::chrono::seconds(3);
    std::ostringstream out;
    out << "{\"phase\":\"WAITING_OBSTACLE\",\"goal_sec\":" << goal.header.stamp.sec
        << ",\"goal_nanosec\":" << goal.header.stamp.nanosec << "}";
    std_msgs::msg::String message;
    message.data = out.str();
    events_->publish(message);
    return BT::NodeStatus::RUNNING;
  }
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor queue_;
  rclcpp::Subscription<StaticGrid>::SharedPtr static_sub_;
  std::vector<rclcpp::Client<GetGrid>::SharedPtr> grids_;
  rclcpp::Subscription<Foot>::SharedPtr foot_sub_;
  StaticGrid::ConstSharedPtr static_;
  Foot::ConstSharedPtr foot_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr events_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr rejected_sub_;
  std_msgs::msg::Header::ConstSharedPtr rejected_path_;
  std::optional<std::vector<uint8_t>> early_patch_;
  Clock::time_point next_map_check_;
  Goal goal_;
  bool escaping_=false,early_escape_=false,saved_attempt_=false;
  std::optional<Pose> escape_anchor_;
  Pose attempt_start_{};
  double paid_back_distance_=0;
  std::optional<XY> witness_,candidate_witness_;
  bool have_goal_ = false, retried_ = false, waiting_ = false;
  bool confirmed_block_ = false, missing_evidence_once_ = false;
  double last_x_ = 0, last_y_ = 0;
  bool block_timer_active_ = false;
  Clock::time_point block_started_at_;
  double block_start_x_ = 0, block_start_y_ = 0;
  unsigned block_retry_count_ = 0;
  Clock::time_point retry_at_;
};
}  // namespace outdoor_navigation
