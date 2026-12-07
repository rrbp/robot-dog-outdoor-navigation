#include "btc_slam/btc_compact_p0.h"
#include "btc_slam/bundle_io.hpp"
#include "btc_slam/common_types.hpp"
#include "btc_slam/semantic_grid.hpp"
#include "btc_slam/tile_cache.hpp"

#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/GncOptimizer.h>
#include <gtsam/nonlinear/GncParams.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <queue>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace btc_slam {

namespace {

using gtsam::symbol_shorthand::X;

int64_t stamp_to_ns(const builtin_interfaces::msg::Time& t) {
  return static_cast<int64_t>(t.sec) * 1000000000LL + static_cast<int64_t>(t.nanosec);
}

gtsam::Pose3 to_gtsam(const Pose6D& p) {
  return gtsam::Pose3(gtsam::Rot3(p.R), gtsam::Point3(p.t));
}

gtsam::Pose3 to_gtsam(const Eigen::Matrix3d& R, const Eigen::Vector3d& t) {
  return gtsam::Pose3(gtsam::Rot3(R), gtsam::Point3(t));
}

Pose6D from_gtsam(const gtsam::Pose3& gp, int64_t ns = 0) {
  Pose6D p;
  p.ns = ns;
  p.R = gp.rotation().matrix();
  p.t = gp.translation();
  return p;
}

gtsam::SharedNoiseModel make_odom_noise(double ds_m) {
  double d = std::max(0.5, ds_m);
  double sig_r = std::max(0.004, 0.0018 * d);
  double sig_xy = std::max(0.03, 0.015 * d);
  double sig_z = std::max(0.02, 0.010 * d);
  gtsam::Vector6 sigmas;
  sigmas << sig_r, sig_r, sig_r, sig_xy, sig_xy, sig_z;
  return gtsam::noiseModel::Diagonal::Sigmas(sigmas);
}

Pose6D odom_msg_to_pose(const nav_msgs::msg::Odometry& msg) {
  Pose6D p;
  p.ns = stamp_to_ns(msg.header.stamp);
  p.t = Eigen::Vector3d(msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z);
  Eigen::Quaterniond q(msg.pose.pose.orientation.w, msg.pose.pose.orientation.x,
                       msg.pose.pose.orientation.y, msg.pose.pose.orientation.z);
  if (q.norm() < 1e-6) q = Eigen::Quaterniond::Identity();
  q.normalize();
  p.R = q.toRotationMatrix();
  return p;
}

bool image_msg_to_bgr(const sensor_msgs::msg::Image& msg, cv::Mat& out_bgr) {
  if (msg.height == 0 || msg.width == 0 || msg.data.empty()) return false;
  if (msg.encoding == "bgr8") {
    cv::Mat view(static_cast<int>(msg.height), static_cast<int>(msg.width), CV_8UC3,
                 const_cast<uint8_t*>(msg.data.data()), msg.step);
    out_bgr = view.clone();
    return true;
  } else if (msg.encoding == "rgb8") {
    cv::Mat view(static_cast<int>(msg.height), static_cast<int>(msg.width), CV_8UC3,
                 const_cast<uint8_t*>(msg.data.data()), msg.step);
    cv::cvtColor(view, out_bgr, cv::COLOR_RGB2BGR);
    return true;
  } else if (msg.encoding == "bgra8") {
    cv::Mat view(static_cast<int>(msg.height), static_cast<int>(msg.width), CV_8UC4,
                 const_cast<uint8_t*>(msg.data.data()), msg.step);
    cv::cvtColor(view, out_bgr, cv::COLOR_BGRA2BGR);
    return true;
  } else if (msg.encoding == "rgba8") {
    cv::Mat view(static_cast<int>(msg.height), static_cast<int>(msg.width), CV_8UC4,
                 const_cast<uint8_t*>(msg.data.data()), msg.step);
    cv::cvtColor(view, out_bgr, cv::COLOR_RGBA2BGR);
    return true;
  } else if (msg.encoding == "mono8") {
    cv::Mat view(static_cast<int>(msg.height), static_cast<int>(msg.width), CV_8UC1,
                 const_cast<uint8_t*>(msg.data.data()), msg.step);
    cv::cvtColor(view, out_bgr, cv::COLOR_GRAY2BGR);
    return true;
  }
  return false;
}

bool image_msg_to_depth(const sensor_msgs::msg::Image& msg, cv::Mat& out_depth) {
  if (msg.height == 0 || msg.width == 0 || msg.data.empty()) return false;
  if (msg.encoding == "16UC1" || msg.encoding == "mono16") {
    cv::Mat view(static_cast<int>(msg.height), static_cast<int>(msg.width), CV_16UC1,
                 const_cast<uint8_t*>(msg.data.data()), msg.step);
    out_depth = view.clone();
    return true;
  } else if (msg.encoding == "32FC1") {
    cv::Mat view(static_cast<int>(msg.height), static_cast<int>(msg.width), CV_32FC1,
                 const_cast<uint8_t*>(msg.data.data()), msg.step);
    out_depth = view.clone();
    return true;
  }
  return false;
}

std::string session_tag(int sid) {
  std::ostringstream ss;
  ss << "s" << std::setw(2) << std::setfill('0') << sid;
  return ss.str();
}

struct LidarFrame {
  int64_t ns = 0;
  Pose6D odom;
  std::vector<Eigen::Vector4f> pts_body;
};

struct StageACandidate {
  int64_t ns = 0;
  double travel_m = 0.0;
  Pose6D est_world;
  Pose6D odom;
};

struct PendingLoop {
  int32_t kf_query = -1;
  int32_t kf_target = -1;
  int32_t sess_target = 0;
  int32_t sess_query = 0;
  Eigen::Matrix3d R_j_i = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t_j_i = Eigen::Vector3d::Zero();
  Eigen::Matrix<double, 6, 6> info = Eigen::Matrix<double, 6, 6>::Identity();
  double ov30 = 0.0;
  double rmse = 0.0;
  bool added = false;
};

struct VisualJob {
  int64_t ns = 0;
  cv::Mat bgr;
  cv::Mat depth;
  CameraIntrinsics cam;
  Pose6D odom;
  int32_t anchor_kf_id = -1;
  Pose6D anchor_odom;
};

struct StampedImagePtr {
  int64_t ns = 0;
  sensor_msgs::msg::Image::ConstSharedPtr msg;
};

}  // namespace

class BtcMappingNode : public rclcpp::Node {
 public:
  BtcMappingNode() : Node("btc_mapping_node") {
    mode_ = declare_parameter<std::string>("mode", "new");
    source_map_dir_ = declare_parameter<std::string>("source_map_dir", "");
    staging_dir_ = declare_parameter<std::string>("staging_dir", "/tmp/btc_mapping_staging");
    map_id_ = declare_parameter<std::string>("map_id", "map_v2");
    display_name_ = declare_parameter<std::string>("display_name", "");
    btc_config_ = declare_parameter<std::string>("btc_config", "");
    extrinsics_path_ = declare_parameter<std::string>("extrinsics_path", "");
    segformer_socket_ = declare_parameter<std::string>("segformer_socket", "");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    double vis_min_dt_ms = declare_parameter<double>("vis_min_dt_ms", 180.0);
    double vis_stationary_dt_ms = declare_parameter<double>("vis_stationary_dt_ms", 980.0);
    vis_motion_dist_m_ = declare_parameter<double>("vis_motion_dist_m", 0.15);
    double vis_motion_yaw_deg = declare_parameter<double>("vis_motion_yaw_deg", 3.5);
    vis_min_dt_ns_ = static_cast<int64_t>(std::llround(std::max(10.0, vis_min_dt_ms) * 1e6));
    vis_stationary_dt_ns_ = static_cast<int64_t>(std::llround(std::max(vis_min_dt_ms, vis_stationary_dt_ms) * 1e6));
    vis_motion_yaw_rad_ = std::max(0.0, vis_motion_yaw_deg) * M_PI / 180.0;

    if (display_name_.empty()) display_name_ = map_id_;
    if (btc_config_.empty()) {
      btc_config_ = "/home/zhaolab/outdoor_navigation/install/btc_slam/share/btc_slam/config/btc_jt128.yaml";
      if (!std::filesystem::exists(btc_config_)) {
        btc_config_ = "/home/zhaolab/outdoor_navigation/application/btc_slam/config/btc_jt128.yaml";
      }
    }
    if (extrinsics_path_.empty()) {
      if (mode_ == "continue" && !source_map_dir_.empty() &&
          std::filesystem::exists(source_map_dir_ + "/localization/extrinsics.yaml")) {
        extrinsics_path_ = source_map_dir_ + "/localization/extrinsics.yaml";
      } else {
        extrinsics_path_ = "/home/zhaolab/outdoor_navigation/application/config/extrinsics.yaml";
      }
    }

    std::filesystem::create_directories(staging_dir_);
    extrinsics_ = load_extrinsics_yaml(extrinsics_path_);
    if (!extrinsics_.has_cam) {
      RCLCPP_WARN(get_logger(), "Camera extrinsics not loaded from %s; semantic RGB-D projection may be degraded.",
                  extrinsics_path_.c_str());
    }

    // Load BTC config
    ConfigSetting cfg;
    std::string cfg_mut = btc_config_;
    load_config_setting(cfg_mut, cfg);
    cfg.skip_near_num_ = 0;
    cfg_ = cfg;

    online_btc_ = std::make_unique<BtcDescManager>(cfg_);
    online_btc_->force_zup_ground_proj_ = true;
    online_btc_->require_upright_search_ = true;

    // Initialize GTSAM ISAM2 with QR factorization (rock-solid for multi-session branching graphs)
    gtsam::ISAM2Params isam_p;
    isam_p.relinearizeThreshold = 0.05;
    isam_p.relinearizeSkip = 1;
    isam_p.factorization = gtsam::ISAM2Params::QR;
    isam2_ = std::make_unique<gtsam::ISAM2>(isam_p);

    if (mode_ == "continue") {
      init_continue_mode();
    } else {
      phase_ = "mapping";
      current_session_id_ = 0;
      next_map_version_ = 1;
      has_map_to_odom_ = true;
      T_map_odom_ = Pose6D{};
      status_message_ = "新建建图进行中";
    }

    seg_client_.set_socket_path(segformer_socket_);

    // Callback groups for MultiThreadedExecutor isolation:
    // (1) odom+cloud, (2) rgb+depth+cam_info, (3) status timer + finalize service
    cbg_lidar_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    cbg_camera_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    cbg_service_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::SubscriptionOptions lidar_sub_opts;
    lidar_sub_opts.callback_group = cbg_lidar_;
    rclcpp::SubscriptionOptions cam_sub_opts;
    cam_sub_opts.callback_group = cbg_camera_;

    // Publishers (do not publish 3 MB /mapping/navigation_grid during online mapping)
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    auto latched_qos = rclcpp::QoS(1).reliable().transient_local();
    pub_status_ = create_publisher<std_msgs::msg::String>("/mapping/status", latched_qos);
    pub_odom_relay_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 10);

    // Subscriptions
    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
        "/lio/odom", rclcpp::QoS(50),
        std::bind(&BtcMappingNode::on_odom, this, std::placeholders::_1),
        lidar_sub_opts);
    sub_cloud_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/lio/cloud_deskewed", rclcpp::QoS(10),
        std::bind(&BtcMappingNode::on_cloud, this, std::placeholders::_1),
        lidar_sub_opts);

    auto cam_qos = rclcpp::SensorDataQoS().keep_last(10);
    sub_rgb_ = create_subscription<sensor_msgs::msg::Image>(
        "/camera/color/image_raw", cam_qos,
        std::bind(&BtcMappingNode::on_rgb, this, std::placeholders::_1),
        cam_sub_opts);
    sub_depth_ = create_subscription<sensor_msgs::msg::Image>(
        "/camera/aligned_depth_to_color/image_raw", cam_qos,
        std::bind(&BtcMappingNode::on_depth, this, std::placeholders::_1),
        cam_sub_opts);
    sub_cam_info_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        "/camera/color/camera_info", cam_qos,
        std::bind(&BtcMappingNode::on_cam_info, this, std::placeholders::_1),
        cam_sub_opts);

    // Service
    srv_finalize_ = create_service<std_srvs::srv::Trigger>(
        "/mapping/finalize",
        std::bind(&BtcMappingNode::on_finalize, this, std::placeholders::_1, std::placeholders::_2),
        rclcpp::ServicesQoS(),
        cbg_service_);

    // Status timer (5 Hz, 200 ms) — live preview runs on dedicated preview_thread_
    diag_last_log_tp_ = std::chrono::steady_clock::now();
    timer_status_ = create_wall_timer(
        std::chrono::milliseconds(200),
        std::bind(&BtcMappingNode::publish_status, this),
        cbg_service_);

    // Worker threads
    running_.store(true);
    mapping_thread_ = std::thread(&BtcMappingNode::mapping_worker_loop, this);
    visual_thread_ = std::thread(&BtcMappingNode::visual_worker_loop, this);
    preview_thread_ = std::thread(&BtcMappingNode::preview_worker_loop, this);

    publish_status();
    RCLCPP_INFO(get_logger(),
                "btc_mapping_node ready (mode=%s, phase=%s, staging=%s, vis_min_dt=%.0fms, vis_stat_dt=%.0fms, vis_motion=%.2fm/%.1fdeg)",
                mode_.c_str(), phase_.c_str(), staging_dir_.c_str(),
                static_cast<double>(vis_min_dt_ns_) * 1e-6,
                static_cast<double>(vis_stationary_dt_ns_) * 1e-6,
                vis_motion_dist_m_, vis_motion_yaw_rad_ * 180.0 / M_PI);
  }

  ~BtcMappingNode() override {
    running_.store(false);
    lidar_cv_.notify_all();
    visual_cv_.notify_all();
    preview_cv_.notify_all();
    if (mapping_thread_.joinable()) mapping_thread_.join();
    if (visual_thread_.joinable()) visual_thread_.join();
    if (preview_thread_.joinable()) preview_thread_.join();
  }

 private:
  void init_continue_mode() {
    if (source_map_dir_.empty() || !std::filesystem::exists(source_map_dir_)) {
      throw std::runtime_error("continue mode requires valid source_map_dir: " + source_map_dir_);
    }
    std::string pg_path = source_map_dir_ + "/mapping_state/pose_graph.bin";
    std::string p03_path = source_map_dir_ + "/mapping_state/p03_grid_state.json";
    std::string btc_map_path = source_map_dir_ + "/localization/btc_map.bin";
    std::string tile_idx_path = source_map_dir_ + "/localization/tiles/tile_index.json";

    auto pg = load_pose_graph_bin(pg_path);
    kfs_ = std::move(pg.kfs);
    edges_ = std::move(pg.edges);
    prior_session_count_ = pg.session_count;
    current_session_id_ = pg.session_count;
    next_map_version_ = pg.map_version + 1;
    old_kf_count_ = static_cast<int32_t>(kfs_.size());
    old_opt_poses_.resize(kfs_.size());
    for (size_t i = 0; i < kfs_.size(); ++i) old_opt_poses_[i] = kfs_[i].opt_pose;

    p03_grid_yaws_ = load_p03_grid_json(p03_path);

    // Load prior sessions' microgrids & BTC locals
    for (int sid = 0; sid < prior_session_count_; ++sid) {
      std::string tag = session_tag(sid);
      std::string mg_p = source_map_dir_ + "/mapping_state/sessions/" + tag + "_microgrids.zst";
      std::string bl_p = source_map_dir_ + "/mapping_state/sessions/" + tag + "_btc_locals.zst";
      if (std::filesystem::exists(mg_p)) {
        load_session_microgrids_zst(mg_p, microgrids_);
      }
      if (std::filesystem::exists(bl_p)) {
        load_session_btc_locals_zst(bl_p, btc_entries_);
      }
    }

    // Reconstruct online_btc_ DB from loaded local BTC entries (each in its own gravity-leveled L_k!)
    online_btc_->plane_cloud_vec_.clear();
    online_btc_->history_binary_list_.clear();
    online_btc_->data_base_.clear();
    for (size_t i = 0; i < btc_entries_.size(); ++i) {
      btc_entries_[i].db_id = static_cast<int32_t>(i);
      online_btc_->plane_cloud_vec_.push_back(btc_entries_[i].planes_local);
      online_btc_->history_binary_list_.push_back(btc_entries_[i].bins_local);
    }
    online_btc_->RebuildDatabaseFromHistory();

    // Reconstruct GTSAM ISAM2 & batch_graph_ keeping ALL old edges intact (only KF_0 prior!)
    if (!kfs_.empty()) {
      gtsam::NonlinearFactorGraph init_fg;
      gtsam::Values init_vals;
      gtsam::Vector6 p_sig;
      p_sig << 1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4;
      auto prior_noise = gtsam::noiseModel::Diagonal::Sigmas(p_sig);
      gtsam::Pose3 p0 = to_gtsam(kfs_[0].opt_pose);
      init_fg.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(X(0), p0, prior_noise);
      known_inliers_.push_back(batch_graph_.size());
      batch_graph_.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(X(0), p0, prior_noise);

      for (size_t k = 0; k < kfs_.size(); ++k) {
        init_vals.insert(X(k), to_gtsam(kfs_[k].opt_pose));
      }

      for (const auto& e : edges_) {
        gtsam::Pose3 dT = to_gtsam(e.R_rel, e.t_rel);
        if (e.kind == 0) {
          auto odom_noise = make_odom_noise(e.ds_m);
          init_fg.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(e.kf_from), X(e.kf_to), dT, odom_noise);
          known_inliers_.push_back(batch_graph_.size());
          batch_graph_.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(e.kf_from), X(e.kf_to), dT, odom_noise);
        } else if (e.kind == 1) {
          auto anc_noise = gtsam::noiseModel::Gaussian::Information(e.info);
          init_fg.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(e.kf_from), X(e.kf_to), dT, anc_noise);
          known_inliers_.push_back(batch_graph_.size());
          batch_graph_.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(e.kf_from), X(e.kf_to), dT, anc_noise);
        } else {
          auto gauss = gtsam::noiseModel::Gaussian::Information(e.info);
          auto robust = gtsam::noiseModel::Robust::Create(
              gtsam::noiseModel::mEstimator::Huber::Create(1.345), gauss);
          init_fg.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(e.kf_from), X(e.kf_to), dT, robust);
          batch_graph_.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(e.kf_from), X(e.kf_to), dT, gauss);
          total_loops_++;
        }
      }
      isam2_->update(init_fg, init_vals);
    }

    // Load world-frame BTC map & 50m tiles for Stage A handover + cross-session loop ICP
    stage_a_btc_ = std::make_unique<BtcDescManager>(cfg_);
    stage_a_btc_->force_zup_ground_proj_ = true;
    stage_a_btc_->require_upright_search_ = true;
    double btc_ms = load_compact_map_world(btc_map_path, stage_a_db_poses_, *stage_a_btc_);
    bool tiles_ok = prior_tiles_.load_index(tile_idx_path, 16);

    phase_ = "continue_waiting_lock";
    has_map_to_odom_ = false;
    status_message_ = "二次建图冷启动双锁定位中（请移动 >= 2 m）";
    RCLCPP_INFO(get_logger(),
                "Continue mode loaded: %zu old KFs, %zu old BTC entries, %zu old microgrids, %zu old edges, "
                "StageA BTC %.1f ms, tiles=%zu (ok=%d)",
                kfs_.size(), btc_entries_.size(), microgrids_.size(), edges_.size(),
                btc_ms, prior_tiles_.total_available_tiles(), static_cast<int>(tiles_ok));
  }

  // Shortest graph distance from src_kf to every KF along odom + handover anchor edges (supports N sessions!)
  std::vector<double> compute_graph_distances(int src_kf) const {
    const size_t N = kfs_.size();
    std::vector<double> dist(N, 1e9);
    if (src_kf < 0 || src_kf >= static_cast<int>(N)) return dist;

    std::vector<std::vector<std::pair<int, double>>> adj(N);
    for (const auto& e : edges_) {
      if (e.kind == 2) continue;  // tree distance along odom + handover anchor chain
      if (e.kf_from < 0 || e.kf_from >= static_cast<int>(N) ||
          e.kf_to < 0 || e.kf_to >= static_cast<int>(N)) continue;
      double w = std::max(0.1, e.t_rel.head<2>().norm());
      adj[e.kf_from].push_back({e.kf_to, w});
      adj[e.kf_to].push_back({e.kf_from, w});
    }

    using P = std::pair<double, int>;
    std::priority_queue<P, std::vector<P>, std::greater<P>> pq;
    dist[src_kf] = 0.0;
    pq.push({0.0, src_kf});
    while (!pq.empty()) {
      auto [d, u] = pq.top();
      pq.pop();
      if (d > dist[u]) continue;
      for (const auto& [v, w] : adj[u]) {
        if (d + w < dist[v]) {
          dist[v] = d + w;
          pq.push({dist[v], v});
        }
      }
    }
    return dist;
  }

  bool lookup_odom_locked(int64_t ns, Pose6D& out) const {
    if (odom_buf_.empty()) return false;
    auto it = std::lower_bound(odom_buf_.begin(), odom_buf_.end(), ns,
                               [](const Pose6D& a, int64_t t) { return a.ns < t; });
    if (it == odom_buf_.begin()) {
      if (std::llabs(it->ns - ns) > 300000000LL) return false;
      out = *it;
      return true;
    }
    if (it == odom_buf_.end()) {
      if (std::llabs(odom_buf_.back().ns - ns) > 300000000LL) return false;
      out = odom_buf_.back();
      return true;
    }
    const auto& p1 = *it;
    const auto& p0 = *(it - 1);
    int64_t dt = p1.ns - p0.ns;
    if (dt <= 0 || dt > 500000000LL) {
      out = (std::llabs(p1.ns - ns) < std::llabs(p0.ns - ns)) ? p1 : p0;
      return true;
    }
    double a = static_cast<double>(ns - p0.ns) / static_cast<double>(dt);
    out.ns = ns;
    out.t = (1.0 - a) * p0.t + a * p1.t;
    out.R = Eigen::Quaterniond(p0.R).slerp(a, Eigen::Quaterniond(p1.R)).toRotationMatrix();
    return true;
  }

  void on_odom(const nav_msgs::msg::Odometry::SharedPtr msg) {
    auto cb_now = std::chrono::steady_clock::now();
    if (has_last_odom_cb_tp_) {
      int64_t gap_us = std::chrono::duration_cast<std::chrono::microseconds>(cb_now - last_odom_cb_tp_).count();
      int64_t prev_max = diag_max_odom_gap_us_.load(std::memory_order_relaxed);
      while (gap_us > prev_max &&
             !diag_max_odom_gap_us_.compare_exchange_weak(prev_max, gap_us, std::memory_order_relaxed)) {}
    }
    last_odom_cb_tp_ = cb_now;
    has_last_odom_cb_tp_ = true;

    pub_odom_relay_->publish(*msg);

    Pose6D p = odom_msg_to_pose(*msg);
    bool publish_tf = false;
    Pose6D t_map_odom_copy;
    {
      std::lock_guard<std::mutex> lk(odom_mtx_);
      if (!odom_buf_.empty()) {
        double ds = (p.t.head<2>() - odom_buf_.back().t.head<2>()).norm();
        if (ds < 5.0) total_odom_travel_m_ += ds;
      }
      odom_buf_.push_back(p);
      if (odom_buf_.size() > 600) odom_buf_.pop_front();
      last_odom_pose_ = p;
      has_odom_ = true;
      publish_tf = has_map_to_odom_;
      t_map_odom_copy = T_map_odom_;
    }

    if (publish_tf) {
      geometry_msgs::msg::TransformStamped tf_msg;
      tf_msg.header.stamp = msg->header.stamp;
      tf_msg.header.frame_id = map_frame_;
      tf_msg.child_frame_id = odom_frame_;
      tf_msg.transform.translation.x = t_map_odom_copy.t.x();
      tf_msg.transform.translation.y = t_map_odom_copy.t.y();
      tf_msg.transform.translation.z = t_map_odom_copy.t.z();
      Eigen::Quaterniond q(t_map_odom_copy.R);
      q.normalize();
      tf_msg.transform.rotation.x = q.x();
      tf_msg.transform.rotation.y = q.y();
      tf_msg.transform.rotation.z = q.z();
      tf_msg.transform.rotation.w = q.w();
      tf_broadcaster_->sendTransform(tf_msg);
    }
  }

  void on_cloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    if (finalizing_.load()) return;
    auto pts = extract_cloud_body(*msg);
    if (pts.empty()) return;
    int64_t ns = stamp_to_ns(msg->header.stamp);

    Pose6D odom;
    {
      std::lock_guard<std::mutex> lk(odom_mtx_);
      if (!lookup_odom_locked(ns, odom)) {
        if (!has_odom_) return;
        odom = last_odom_pose_;
        odom.ns = ns;
      }
    }

    LidarFrame lf;
    lf.ns = ns;
    lf.odom = odom;
    lf.pts_body = std::move(pts);

    {
      std::lock_guard<std::mutex> lk(lidar_q_mtx_);
      if (lidar_queue_.size() > 100) lidar_queue_.pop_front();
      lidar_queue_.push_back(std::move(lf));
    }
    lidar_cv_.notify_one();
  }

  void on_cam_info(const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
    std::lock_guard<std::mutex> lk(cam_mtx_);
    if (msg->k[0] > 1.0 && msg->k[4] > 1.0) {
      cam_intr_.fx = msg->k[0];
      cam_intr_.fy = msg->k[4];
      cam_intr_.cx = msg->k[2];
      cam_intr_.cy = msg->k[5];
      cam_intr_.width = static_cast<int>(msg->width);
      cam_intr_.height = static_cast<int>(msg->height);
    }
  }

  void on_rgb(const sensor_msgs::msg::Image::ConstSharedPtr msg) {
    if (finalizing_.load()) return;
    int64_t ns = stamp_to_ns(msg->header.stamp);
    {
      std::lock_guard<std::mutex> lk(cam_mtx_);
      rgb_ring_.push_back({ns, msg});
      while (rgb_ring_.size() > 4) rgb_ring_.pop_front();
    }
    try_enqueue_visual();
  }

  void on_depth(const sensor_msgs::msg::Image::ConstSharedPtr msg) {
    if (finalizing_.load()) return;
    int64_t ns = stamp_to_ns(msg->header.stamp);
    {
      std::lock_guard<std::mutex> lk(cam_mtx_);
      depth_ring_.push_back({ns, msg});
      while (depth_ring_.size() > 4) depth_ring_.pop_front();
    }
    try_enqueue_visual();
  }

  void try_enqueue_visual() {
    if (finalizing_.load()) return;
    if (!mapping_active_for_vis_.load(std::memory_order_acquire)) return;

    sensor_msgs::msg::Image::ConstSharedPtr sel_rgb;
    sensor_msgs::msg::Image::ConstSharedPtr sel_depth;
    CameraIntrinsics cam_copy;
    int64_t sel_ns = 0;
    bool had_last = false;
    int64_t last_ns = 0;
    Pose6D last_odom;
    uint64_t last_ep = 0;

    {
      std::lock_guard<std::mutex> lk(cam_mtx_);
      if (!cam_intr_.valid() || rgb_ring_.empty() || depth_ring_.empty()) return;

      had_last = has_last_vis_enqueued_;
      last_ns = last_vis_enqueued_ns_;
      last_odom = last_vis_enq_odom_;
      last_ep = last_vis_gate_epoch_;

      // Fast pre-copy ceiling: 180 ms lets 15 Hz (66.7 ms) hit 3*66.7 = 200 ms (5.0 Hz steady)
      int64_t newest_rgb_ns = rgb_ring_.back().ns;
      if (had_last && newest_rgb_ns >= last_ns &&
          (newest_rgb_ns - last_ns) < vis_min_dt_ns_) {
        return;
      }

      // Find closest (rgb, depth) pair in the 4-frame rings with |t_rgb - t_depth| <= 120 ms
      int64_t best_dt = 120000001LL;
      for (auto rit = rgb_ring_.rbegin(); rit != rgb_ring_.rend(); ++rit) {
        if (had_last && rit->ns >= last_ns &&
            (rit->ns - last_ns) < vis_min_dt_ns_) {
          continue;
        }
        for (const auto& d : depth_ring_) {
          int64_t dt = std::llabs(rit->ns - d.ns);
          if (dt < best_dt) {
            best_dt = dt;
            sel_rgb = rit->msg;
            sel_depth = d.msg;
            sel_ns = rit->ns;
          }
        }
      }
      if (!sel_rgb || !sel_depth) return;
      cam_copy = cam_intr_;
    }

    int32_t anchor_kf = -1;
    Pose6D anchor_odom;
    {
      std::lock_guard<std::mutex> alk(anchor_mtx_);
      if (vis_anchor_kf_id_ < 0) return;
      anchor_kf = vis_anchor_kf_id_;
      anchor_odom = vis_anchor_odom_;
    }

    Pose6D odom;
    {
      std::lock_guard<std::mutex> olk(odom_mtx_);
      if (!lookup_odom_locked(sel_ns, odom)) {
        if (!has_odom_) return;
        odom = last_odom_pose_;
      }
    }

    // Motion & relocalization gate BEFORE image copy/cvtColor (zero wasted CPU when stationary)
    uint64_t cur_ep = vis_gate_reset_epoch_.load(std::memory_order_acquire);
    bool is_first_or_time_jump = (!had_last || sel_ns < last_ns);
    bool is_reloc_reset = (!is_first_or_time_jump && cur_ep != last_ep);
    int64_t dt_ns = had_last ? (sel_ns - last_ns) : 0;
    bool is_heartbeat = (!is_first_or_time_jump && !is_reloc_reset && dt_ns >= vis_stationary_dt_ns_);
    bool is_moved = false;
    if (!is_first_or_time_jump && !is_reloc_reset && !is_heartbeat) {
      double ds = (odom.t.head<2>() - last_odom.t.head<2>()).norm();
      double dyaw = std::abs(wrap_pi(yaw_of(odom.R) - yaw_of(last_odom.R)));
      is_moved = (ds >= vis_motion_dist_m_) || (dyaw >= vis_motion_yaw_rad_);
    }
    if (!is_first_or_time_jump && !is_reloc_reset && !is_heartbeat && !is_moved) {
      return;
    }

    // Convert ONLY the gated pair outside cam_mtx_
    cv::Mat bgr;
    cv::Mat dep;
    if (!image_msg_to_bgr(*sel_rgb, bgr) || !image_msg_to_depth(*sel_depth, dep)) return;

    {
      std::lock_guard<std::mutex> lk(cam_mtx_);
      has_last_vis_enqueued_ = true;
      last_vis_enqueued_ns_ = sel_ns;
      last_vis_enq_odom_ = odom;
      last_vis_gate_epoch_ = cur_ep;
    }

    VisualJob job;
    job.ns = sel_ns;
    job.bgr = std::move(bgr);
    job.depth = std::move(dep);
    job.cam = cam_copy;
    job.odom = odom;
    job.anchor_kf_id = anchor_kf;
    job.anchor_odom = anchor_odom;

    {
      std::lock_guard<std::mutex> vk(visual_q_mtx_);
      if (visual_queue_.size() >= 6) visual_queue_.pop_front();
      visual_queue_.push_back(std::move(job));
    }
    diag_vis_enq_.fetch_add(1, std::memory_order_relaxed);
    if (is_first_or_time_jump || is_reloc_reset) {
      diag_vis_enq_reloc_.fetch_add(1, std::memory_order_relaxed);
    } else if (is_moved) {
      diag_vis_enq_motion_.fetch_add(1, std::memory_order_relaxed);
    } else {
      diag_vis_enq_hb_.fetch_add(1, std::memory_order_relaxed);
    }
    visual_cv_.notify_one();
  }

  void build_window_local_cloud(
      const std::deque<LidarFrame>& ring, size_t count,
      pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_out,
      std::vector<Eigen::Vector3d>* vec_out,
      Eigen::Matrix3d& R_level_out) const {
    size_t n = std::min(count, ring.size());
    size_t start_i = ring.size() - n;
    const auto& ref = ring.back().odom;
    R_level_out = gravity_level_rot(ref.R);
    cloud_out.reset(new pcl::PointCloud<pcl::PointXYZI>());
    cloud_out->reserve(n * 12000);
    if (vec_out) {
      vec_out->clear();
      vec_out->reserve(n * 12000);
    }
    for (size_t i = start_i; i < ring.size(); ++i) {
      const auto& f = ring[i];
      Eigen::Matrix3d R_rel = R_level_out * f.odom.R;
      Eigen::Vector3d t_rel = R_level_out * (f.odom.t - ref.t);
      for (const auto& pt : f.pts_body) {
        Eigen::Vector3d pl = R_rel * Eigen::Vector3d(pt.x(), pt.y(), pt.z()) + t_rel;
        pcl::PointXYZI q;
        q.x = static_cast<float>(pl.x());
        q.y = static_cast<float>(pl.y());
        q.z = static_cast<float>(pl.z());
        q.intensity = pt.w();
        cloud_out->push_back(q);
        if (vec_out) vec_out->push_back(pl);
      }
    }
  }

  void build_local_neighbor_ref(
      int center_kf, int half_win,
      pcl::PointCloud<pcl::PointXYZ>::Ptr& ref_xyz,
      pcl::PointCloud<pcl::PointXYZINormal>::Ptr& ref_norm,
      pcl::KdTreeFLANN<pcl::PointXYZ>& ref_tree) const {
    Eigen::Matrix3d R_W_Lc; Eigen::Vector3d t_W_Lc;
    kf_local_to_world_tf(kfs_[center_kf], kfs_[center_kf].opt_pose, R_W_Lc, t_W_Lc);
    Eigen::Matrix3d R_Lc_W = R_W_Lc.transpose();

    std::vector<Eigen::Vector3f> raw;
    raw.reserve((2 * half_win + 1) * 3500);
    int sess = kfs_[center_kf].session_id;
    int lo = std::max(0, center_kf - half_win);
    int hi = std::min(static_cast<int>(kfs_.size()) - 1, center_kf + half_win);
    for (int k = lo; k <= hi; ++k) {
      if (kfs_[k].session_id != sess || kfs_[k].local_submap_02m.empty()) continue;
      Eigen::Matrix3d R_W_Lk; Eigen::Vector3d t_W_Lk;
      kf_local_to_world_tf(kfs_[k], kfs_[k].opt_pose, R_W_Lk, t_W_Lk);
      Eigen::Matrix3d R_rel = R_Lc_W * R_W_Lk;
      Eigen::Vector3d t_rel = R_Lc_W * (t_W_Lk - t_W_Lc);
      for (const auto& p : kfs_[k].local_submap_02m) {
        Eigen::Vector3d q = R_rel * p.cast<double>() + t_rel;
        raw.emplace_back(static_cast<float>(q.x()), static_cast<float>(q.y()), static_cast<float>(q.z()));
      }
    }
    auto ds = voxel_downsample(raw, 0.20f);
    build_normals_and_kdtree(ds, ref_xyz, ref_norm, ref_tree, 12);
  }

  void process_continue_stage_a(const LidarFrame& lf) {
    if (!stage_a_btc_ || prior_tiles_.empty() || scan_ring_.size() < 3) return;
    if (last_stage_a_ns_ > 0 && (lf.ns - last_stage_a_ns_) < 950000000LL) return;
    last_stage_a_ns_ = lf.ns;

    double cur_travel = 0.0;
    {
      std::lock_guard<std::mutex> lk(odom_mtx_);
      cur_travel = total_odom_travel_m_;
    }

    pcl::PointCloud<pcl::PointXYZI>::Ptr q_cloud;
    std::vector<Eigen::Vector3d> q_vec;
    Eigen::Matrix3d R_level;
    build_window_local_cloud(scan_ring_, 3, q_cloud, &q_vec, R_level);

    int qid = static_cast<int>(stage_a_btc_->plane_cloud_vec_.size());
    std::vector<BTC> q_btcs;
    stage_a_btc_->GenerateBtcDescs(q_cloud, qid, q_btcs);

    std::pair<int, double> res(-1, 0.0);
    std::pair<Eigen::Vector3d, Eigen::Matrix3d> tf{Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity()};
    std::vector<std::pair<BTC, BTC>> mp;
    if (!q_btcs.empty()) stage_a_btc_->SearchLoop(q_btcs, res, tf, mp);

    int mdb = res.first;
    bool coarse_ok = false;
    if (mdb >= 0 && mdb < static_cast<int>(stage_a_db_poses_.size())) {
      stage_a_btc_->PlaneGeomrtricIcp(stage_a_btc_->plane_cloud_vec_.back(),
                                      stage_a_btc_->plane_cloud_vec_[mdb], tf);
      coarse_ok = (tf.second(2, 2) >= 0.85);
    }
    stage_a_btc_->plane_cloud_vec_.pop_back();
    stage_a_btc_->history_binary_list_.pop_back();

    // Prune candidates > 20 s
    while (!stage_a_cands_.empty() &&
           static_cast<double>(lf.ns - stage_a_cands_.front().ns) * 1e-9 > 20.0) {
      stage_a_cands_.pop_front();
    }

    if (!coarse_ok) {
      std::lock_guard<std::mutex> lk(state_mtx_);
      double_lock_hits_ = stage_a_cands_.empty() ? 0 : 1;
      return;
    }

    auto s2 = run_icp_tiled_3x3(q_vec, prior_tiles_, tf.second, tf.first, false, 15, 0.8, 3000);
    double dt_s2 = (s2.t - tf.first).norm();
    double dr_s2 = rot_err_deg(s2.R, tf.second);
    bool s2_ok = (s2.R(2, 2) >= 0.90) && (s2.inlier_ratio_30cm >= 0.58) &&
                 (s2.inlier_rmse_m <= 0.16) && (dt_s2 <= 2.5) && (dr_s2 <= 10.0);
    if (!s2_ok) return;

    Eigen::Matrix3d R_L_B = R_level * lf.odom.R;
    Pose6D est_w;
    est_w.ns = lf.ns;
    est_w.R = s2.R * R_L_B;
    est_w.t = s2.t;

    StageACandidate cand{lf.ns, cur_travel, est_w, lf.odom};
    bool confirmed = false;
    for (const auto& prev : stage_a_cands_) {
      if (cand.travel_m - prev.travel_m < 2.0) continue;
      Eigen::Matrix3d dR_lio = prev.odom.R.transpose() * cand.odom.R;
      Eigen::Vector3d dt_lio = prev.odom.R.transpose() * (cand.odom.t - prev.odom.t);
      Eigen::Matrix3d R_pred = prev.est_world.R * dR_lio;
      Eigen::Vector3d t_pred = prev.est_world.R * dt_lio + prev.est_world.t;
      double terr = (t_pred - cand.est_world.t).norm();
      double rerr = rot_err_deg(R_pred, cand.est_world.R);
      if (terr < 1.0 && rerr < 3.0) {
        confirmed = true;
        RCLCPP_INFO(get_logger(),
                    "[Continue Mode] Stage A Double-Lock CONFIRMED (travel=%.2fm, LIO_err=%.3fm/%.2fdeg, ov30=%.1f%%, rmse=%.3fm)",
                    cand.travel_m - prev.travel_m, terr, rerr, s2.inlier_ratio_30cm * 100.0, s2.inlier_rmse_m);
        break;
      }
    }
    stage_a_cands_.push_back(cand);

    if (!confirmed) {
      std::lock_guard<std::mutex> lk(state_mtx_);
      double_lock_hits_ = 1;
      return;
    }

    // Confirmed! Inject handover anchor edge (KF_anchor -> KF_new_0) and switch to phase="mapping"!
    int32_t anchor_kf = 0;
    double best_d = 1e9;
    for (int32_t k = 0; k < old_kf_count_; ++k) {
      double d = (kfs_[k].opt_pose.t - est_w.t).norm();
      if (d < best_d) {
        best_d = d;
        anchor_kf = k;
      }
    }
    handover_anchor_kf_ = anchor_kf;
    handover_world_pose_ = est_w;
    handover_s2_info_W_ = s2.info_L;

    Pose6D map_to_odom = est_w.compose(lf.odom.inverse());
    {
      std::lock_guard<std::mutex> olk(odom_mtx_);
      T_map_odom_ = map_to_odom;
      has_map_to_odom_ = true;
    }
    {
      std::lock_guard<std::mutex> slk(state_mtx_);
      double_lock_hits_ = 2;
      phase_ = "mapping";
      status_message_ = "二次建图已双锁接入，正在继续建图";
    }
    // Reset visual motion gate so post-relocalization visual frame is captured immediately
    vis_gate_reset_epoch_.fetch_add(1, std::memory_order_release);
    // Immediately create first KF of this continuation session on this exact frame!
    process_mapping_frame(lf, true);
  }

  void run_online_loop_check(int32_t curr_kf_id, const LidarFrame& lf) {
    if (btc_entries_.empty() || scan_ring_.size() < 5) return;

    pcl::PointCloud<pcl::PointXYZI>::Ptr q_cloud;
    std::vector<Eigen::Vector3d> q_vec;
    Eigen::Matrix3d R_level;
    build_window_local_cloud(scan_ring_, 5, q_cloud, &q_vec, R_level);

    auto gdist = compute_graph_distances(curr_kf_id);
    online_btc_->db_id_filter_ = [&](int db_id) -> bool {
      if (db_id < 0 || db_id >= static_cast<int>(btc_entries_.size())) return false;
      int tgt_kf = btc_entries_[db_id].kf_id;
      if (tgt_kf < 0 || tgt_kf >= static_cast<int>(gdist.size())) return false;
      return gdist[tgt_kf] >= 40.0;
    };

    int q_fid = static_cast<int>(online_btc_->plane_cloud_vec_.size());
    std::vector<BTC> q_btcs;
    online_btc_->GenerateBtcDescs(q_cloud, q_fid, q_btcs);

    std::pair<int, double> search_res(-1, 0.0);
    std::pair<Eigen::Vector3d, Eigen::Matrix3d> loop_tf{Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity()};
    std::vector<std::pair<BTC, BTC>> matched_pairs;
    if (!q_btcs.empty()) {
      online_btc_->SearchLoop(q_btcs, search_res, loop_tf, matched_pairs);
    }

    int mdb = search_res.first;
    bool accepted_s2 = false;
    PendingLoop cand;
    if (mdb >= 0 && mdb < static_cast<int>(btc_entries_.size())) {
      online_btc_->PlaneGeomrtricIcp(online_btc_->plane_cloud_vec_.back(),
                                     online_btc_->plane_cloud_vec_[mdb], loop_tf);
      double r22 = loop_tf.second(2, 2);
      int32_t tgt_kf = btc_entries_[mdb].kf_id;

      IcpResult s2;
      Eigen::Matrix3d R_Lj_Li = Eigen::Matrix3d::Identity();
      Eigen::Vector3d t_Lj_Li = Eigen::Vector3d::Zero();
      Eigen::Matrix<double, 6, 6> info_Lj = Eigen::Matrix<double, 6, 6>::Identity();
      double dt_s2 = 99.0, dr_s2 = 99.0;

      if (kfs_[tgt_kf].session_id == current_session_id_) {
        // Intra-current-session: +-2 local neighbor submap ICP
        pcl::PointCloud<pcl::PointXYZ>::Ptr ref_xyz;
        pcl::PointCloud<pcl::PointXYZINormal>::Ptr ref_norm;
        pcl::KdTreeFLANN<pcl::PointXYZ> ref_tree;
        build_local_neighbor_ref(tgt_kf, 2, ref_xyz, ref_norm, ref_tree);
        s2 = run_icp_local_pcl(q_vec, ref_norm, ref_tree, loop_tf.second, loop_tf.first, 15, 0.8, 3000);
        R_Lj_Li = s2.R;
        t_Lj_Li = s2.t;
        info_Lj = s2.info_L;
        dt_s2 = (s2.t - loop_tf.first).norm();
        dr_s2 = rot_err_deg(s2.R, loop_tf.second);
      } else if (!prior_tiles_.empty()) {
        // Cross-session target: use old 3x3 50m tiles directly!
        Eigen::Matrix3d R_W_Lj; Eigen::Vector3d t_W_Lj;
        kf_local_to_world_tf(kfs_[tgt_kf], kfs_[tgt_kf].opt_pose, R_W_Lj, t_W_Lj);
        Eigen::Matrix3d init_R_W_Li = R_W_Lj * loop_tf.second;
        Eigen::Vector3d init_t_W_Li = R_W_Lj * loop_tf.first + t_W_Lj;
        s2 = run_icp_tiled_3x3(q_vec, prior_tiles_, init_R_W_Li, init_t_W_Li, false, 15, 0.8, 3000);
        R_Lj_Li = R_W_Lj.transpose() * s2.R;
        t_Lj_Li = R_W_Lj.transpose() * (s2.t - t_W_Lj);
        // Rotate left-perturbation info from W to L_j (lever arm in s2.info_L was centered at t_W_Li, so pure rotation maps cleanly)
        Eigen::Matrix<double, 6, 6> Rblk = Eigen::Matrix<double, 6, 6>::Zero();
        Rblk.block<3, 3>(0, 0) = R_W_Lj.transpose();
        Rblk.block<3, 3>(3, 3) = R_W_Lj.transpose();
        info_Lj = Rblk * s2.info_L * Rblk.transpose();
        dt_s2 = (s2.t - init_t_W_Li).norm();
        dr_s2 = rot_err_deg(s2.R, init_R_W_Li);
      }

      bool s2_ok = (r22 >= 0.70) && (s2.inlier_ratio_30cm >= 0.55) &&
                   (s2.inlier_rmse_m <= 0.16) && (dt_s2 <= 2.5) && (dr_s2 <= 10.0);
      if (s2_ok) {
        const Eigen::Matrix3d& R_Lj_Bj = kfs_[tgt_kf].R_L_B;
        const Eigen::Matrix3d& R_Li_Bi = kfs_[curr_kf_id].R_L_B;
        Eigen::Matrix3d R_Bj_Bi = R_Lj_Bj.transpose() * R_Lj_Li * R_Li_Bi;
        Eigen::Vector3d t_Bj_Bi = R_Lj_Bj.transpose() * t_Lj_Li;
        auto info_B = convert_and_regularize_info_for_gtsam(info_Lj, R_Lj_Bj, R_Bj_Bi, t_Bj_Bi);

        cand.kf_query = curr_kf_id;
        cand.kf_target = tgt_kf;
        cand.sess_target = kfs_[tgt_kf].session_id;
        cand.sess_query = kfs_[curr_kf_id].session_id;
        cand.R_j_i = R_Bj_Bi;
        cand.t_j_i = t_Bj_Bi;
        cand.info = info_B;
        cand.ov30 = s2.inlier_ratio_30cm;
        cand.rmse = s2.inlier_rmse_m;
        accepted_s2 = true;
      }
    }

    online_btc_->plane_cloud_vec_.pop_back();
    online_btc_->history_binary_list_.pop_back();
    online_btc_->db_id_filter_ = nullptr;

    if (!accepted_s2) return;

    // 2-frame LIO consistency gate (< 1.0 m, < 3.0 deg)
    auto implied_world = [&](const PendingLoop& pl) -> Pose6D {
      const auto& Tj = kfs_[pl.kf_target].opt_pose;
      Pose6D out;
      out.R = Tj.R * pl.R_j_i;
      out.t = Tj.R * pl.t_j_i + Tj.t;
      return out;
    };
    Pose6D Tw_c = implied_world(cand);
    int matched_prev = -1;
    for (int pi = static_cast<int>(pending_loops_.size()) - 1; pi >= 0; --pi) {
      const auto& prev = pending_loops_[pi];
      if (prev.sess_query != cand.sess_query) continue;
      double d_travel = kfs_[cand.kf_query].cum_odom_dist - kfs_[prev.kf_query].cum_odom_dist;
      if (d_travel < 2.0) continue;
      if (d_travel > 40.0) break;
      const auto& Op = kfs_[prev.kf_query].odom_pose;
      const auto& Oc = kfs_[cand.kf_query].odom_pose;
      Eigen::Matrix3d dR_lio = Op.R.transpose() * Oc.R;
      Eigen::Vector3d dt_lio = Op.R.transpose() * (Oc.t - Op.t);
      Pose6D Tw_p = implied_world(prev);
      Eigen::Matrix3d R_pred = Tw_p.R * dR_lio;
      Eigen::Vector3d t_pred = Tw_p.R * dt_lio + Tw_p.t;
      double terr = (t_pred - Tw_c.t).norm();
      double rerr = rot_err_deg(R_pred, Tw_c.R);
      if (terr < 1.0 && rerr < 3.0) {
        matched_prev = pi;
        break;
      }
    }

    auto commit_loop = [&](PendingLoop& pl) {
      if (pl.added) return;
      pl.added = true;
      auto gauss = gtsam::noiseModel::Gaussian::Information(pl.info);
      auto robust = gtsam::noiseModel::Robust::Create(
          gtsam::noiseModel::mEstimator::Huber::Create(1.345), gauss);
      gtsam::Pose3 rel = to_gtsam(pl.R_j_i, pl.t_j_i);

      gtsam::NonlinearFactorGraph inc;
      inc.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(pl.kf_target), X(pl.kf_query), rel, robust);
      isam2_->update(inc);
      gtsam::Values est = isam2_->calculateEstimate();
      std::vector<Pose6D> est_poses(kfs_.size());
      for (size_t k = 0; k < kfs_.size(); ++k) {
        est_poses[k] = from_gtsam(est.at<gtsam::Pose3>(X(k)), kfs_[k].ns);
      }

      batch_graph_.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(pl.kf_target), X(pl.kf_query), rel, gauss);
      BetweenFactorRecord rec;
      rec.kf_from = pl.kf_target;
      rec.kf_to = pl.kf_query;
      rec.kind = 2;
      rec.R_rel = pl.R_j_i;
      rec.t_rel = pl.t_j_i;
      rec.info = pl.info;
      edges_.push_back(rec);

      int loops_now = 0;
      bool prior_moved = false;
      {
        std::lock_guard<std::mutex> slk(state_mtx_);
        for (size_t k = 0; k < kfs_.size(); ++k) {
          if (!prior_moved && kfs_[k].session_id < current_session_id_) {
            double dt = (est_poses[k].t - kfs_[k].opt_pose.t).norm();
            double dr = rot_err_deg(est_poses[k].R, kfs_[k].opt_pose.R);
            if (dt >= 0.02 || dr >= 0.10) {
              prior_moved = true;
            }
          }
          kfs_[k].opt_pose = est_poses[k];
        }
        total_loops_++;
        loops_now = total_loops_;
      }
      if (prior_moved) {
        prior_pose_ver_.fetch_add(1, std::memory_order_release);
      }
      cur_pose_ver_.fetch_add(1, std::memory_order_release);
      loop_dirty_preview_.store(true);
      preview_cv_.notify_one();

      // Refresh live TF map -> odom from latest KF
      Pose6D map_to_odom = kfs_.back().opt_pose.compose(kfs_.back().odom_pose.inverse());
      {
        std::lock_guard<std::mutex> olk(odom_mtx_);
        T_map_odom_ = map_to_odom;
      }
      vis_gate_reset_epoch_.fetch_add(1, std::memory_order_release);
      RCLCPP_INFO(get_logger(),
                  "Online loop CONFIRMED #%d: KF %d (s%d) -> KF %d (s%d) | ov30=%.1f%% rmse=%.3fm",
                  loops_now, pl.kf_target, pl.sess_target, pl.kf_query, pl.sess_query,
                  pl.ov30 * 100.0, pl.rmse);
    };

    if (matched_prev >= 0) {
      commit_loop(pending_loops_[matched_prev]);
      commit_loop(cand);
    }
    pending_loops_.push_back(cand);
    (void)lf;
  }

  void process_mapping_frame(const LidarFrame& lf, bool force_first_kf = false) {
    bool is_first_of_session = (session_kf_count_ == 0);
    bool make_kf = force_first_kf || is_first_of_session;
    if (!make_kf) {
      const auto& prev_p = kfs_.back().odom_pose;
      double d = (lf.odom.t - prev_p.t).norm();
      double r = rot_err_deg(lf.odom.R, prev_p.R);
      if (d >= 2.0 || r >= 15.0) make_kf = true;
    }

    // Buffer segment points for the current KF interval
    seg_scans_.push_back(lf);
    if (seg_scans_.size() > 60) seg_scans_.pop_front();
    if (!make_kf) return;

    // Fine-grained locking: ALL heavy compute (submap voxelization, L4 microgrid, ISAM2,
    // BTC loop check & DB insert) executes OUTSIDE state_mtx_; state_mtx_ is locked only for
    // < 0.2 ms commits. mapping_thread_ is the sole online mutator of kfs_/edges_/isam2_/online_btc_.
    int32_t kf_id = static_cast<int32_t>(kfs_.size());
    MappingKF kf;
    kf.kf_id = kf_id;
    kf.session_id = current_session_id_;
    kf.ns = lf.ns;
    kf.odom_pose = lf.odom;
    Eigen::Matrix3d R_level = gravity_level_rot(lf.odom.R);
    kf.R_L_B = R_level * lf.odom.R;
    if (!is_first_of_session) {
      session_cum_dist_ += (kf.odom_pose.t.head<2>() - kfs_.back().odom_pose.t.head<2>()).norm();
    }
    kf.cum_odom_dist = session_cum_dist_;

    // Accumulate 0.20m local submap in L_k from segment scans (OUTSIDE state_mtx_)
    std::vector<Eigen::Vector3f> seg_pts;
    seg_pts.reserve(seg_scans_.size() * 8000);
    for (const auto& sf : seg_scans_) {
      Eigen::Matrix3d R_rel = R_level * sf.odom.R;
      Eigen::Vector3d t_rel = R_level * (sf.odom.t - kf.odom_pose.t);
      for (const auto& pt : sf.pts_body) {
        Eigen::Vector3d pl = R_rel * Eigen::Vector3d(pt.x(), pt.y(), pt.z()) + t_rel;
        seg_pts.emplace_back(static_cast<float>(pl.x()), static_cast<float>(pl.y()), static_cast<float>(pl.z()));
      }
    }
    kf.local_submap_02m = voxel_downsample(seg_pts, 0.20f);
    seg_scans_.clear();

    // Build L4 LiDAR wall & building facade sample BEFORE locking state_mtx_
    MicrogridSample l_smp = build_local_microgrid_v2(
        cv::Mat(), cv::Mat(), CameraIntrinsics{},
        extrinsics_.R_base_cam, extrinsics_.t_base_cam,
        kf.R_L_B, &lf.pts_body, 0.10f, 10.0f, 2);
    l_smp.session_id = current_session_id_;
    l_smp.anchor_kf_id = kf_id;
    l_smp.rel_x = 0.0f;
    l_smp.rel_y = 0.0f;
    l_smp.rel_yaw = 0.0f;

    // Update GTSAM ISAM2 & batch graph OUTSIDE state_mtx_
    gtsam::NonlinearFactorGraph inc_fg;
    gtsam::Values inc_vals;

    if (kf_id == 0) {
      gtsam::Vector6 p_sig;
      p_sig << 1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4;
      auto prior_noise = gtsam::noiseModel::Diagonal::Sigmas(p_sig);
      gtsam::Pose3 p0 = to_gtsam(kf.odom_pose);
      inc_fg.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(X(0), p0, prior_noise);
      inc_vals.insert(X(0), p0);
      known_inliers_.push_back(batch_graph_.size());
      batch_graph_.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(X(0), p0, prior_noise);
      kf.opt_pose = kf.odom_pose;
    } else if (is_first_of_session && mode_ == "continue") {
      // Handover anchor edge: BetweenFactor(X(handover_anchor_kf_), X(kf_id), T_anchor_new0, Omega_anchor)
      const auto& anc_kf = kfs_[handover_anchor_kf_];
      Eigen::Matrix3d R_Ba_Bn = anc_kf.opt_pose.R.transpose() * handover_world_pose_.R;
      Eigen::Vector3d t_Ba_Bn = anc_kf.opt_pose.R.transpose() * (handover_world_pose_.t - anc_kf.opt_pose.t);

      // Transform handover world info into L_anchor, then into GTSAM tangent
      Eigen::Matrix3d R_W_La; Eigen::Vector3d t_W_La;
      kf_local_to_world_tf(anc_kf, anc_kf.opt_pose, R_W_La, t_W_La);
      Eigen::Matrix<double, 6, 6> Rblk = Eigen::Matrix<double, 6, 6>::Zero();
      Rblk.block<3, 3>(0, 0) = R_W_La.transpose();
      Rblk.block<3, 3>(3, 3) = R_W_La.transpose();
      Eigen::Matrix<double, 6, 6> info_La = Rblk * handover_s2_info_W_ * Rblk.transpose();
      auto info_anc = convert_and_regularize_info_for_gtsam(info_La, anc_kf.R_L_B, R_Ba_Bn, t_Ba_Bn);
      auto anc_noise = gtsam::noiseModel::Gaussian::Information(info_anc);
      gtsam::Pose3 dT_anc = to_gtsam(R_Ba_Bn, t_Ba_Bn);
      gtsam::Pose3 p_n0 = to_gtsam(anc_kf.opt_pose) * dT_anc;

      inc_fg.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(handover_anchor_kf_), X(kf_id), dT_anc, anc_noise);
      inc_vals.insert(X(kf_id), p_n0);
      known_inliers_.push_back(batch_graph_.size());
      batch_graph_.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(handover_anchor_kf_), X(kf_id), dT_anc, anc_noise);

      BetweenFactorRecord rec;
      rec.kf_from = handover_anchor_kf_;
      rec.kf_to = kf_id;
      rec.kind = 1;
      rec.R_rel = R_Ba_Bn;
      rec.t_rel = t_Ba_Bn;
      rec.info = info_anc;
      rec.ds_m = t_Ba_Bn.norm();
      edges_.push_back(rec);

      kf.opt_pose = from_gtsam(p_n0, kf.ns);
    } else {
      const auto& prev_kf = kfs_.back();
      Eigen::Matrix3d dR = prev_kf.odom_pose.R.transpose() * kf.odom_pose.R;
      Eigen::Vector3d dt = prev_kf.odom_pose.R.transpose() * (kf.odom_pose.t - prev_kf.odom_pose.t);
      double ds = dt.norm();
      gtsam::Pose3 dT = to_gtsam(dR, dt);
      auto odom_noise = make_odom_noise(ds);
      gtsam::Pose3 pred = to_gtsam(prev_kf.opt_pose) * dT;

      inc_fg.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(kf_id - 1), X(kf_id), dT, odom_noise);
      inc_vals.insert(X(kf_id), pred);
      known_inliers_.push_back(batch_graph_.size());
      batch_graph_.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(kf_id - 1), X(kf_id), dT, odom_noise);

      BetweenFactorRecord rec;
      rec.kf_from = kf_id - 1;
      rec.kf_to = kf_id;
      rec.kind = 0;
      rec.R_rel = dR;
      rec.t_rel = dt;
      rec.ds_m = ds;
      edges_.push_back(rec);

      kf.opt_pose = from_gtsam(pred, kf.ns);
    }

    isam2_->update(inc_fg, inc_vals);
    int32_t next_sess_kfs = session_kf_count_ + 1;
    std::vector<Pose6D> est_poses;
    if (next_sess_kfs % 10 == 1) {
      gtsam::Values est = isam2_->calculateEstimate();
      est_poses.resize(static_cast<size_t>(kf_id) + 1);
      for (int32_t k = 0; k < kf_id; ++k) {
        est_poses[k] = from_gtsam(est.at<gtsam::Pose3>(X(k)), kfs_[k].ns);
      }
      est_poses[kf_id] = from_gtsam(est.at<gtsam::Pose3>(X(kf_id)), kf.ns);
      kf.opt_pose = est_poses[kf_id];
    }

    // Brief (< 0.2 ms) state_mtx_ commit of new KF, updated poses, and L4 microgrid
    {
      std::lock_guard<std::mutex> slk(state_mtx_);
      kfs_.push_back(std::move(kf));
      session_kf_count_ = next_sess_kfs;
      if (!est_poses.empty()) {
        for (size_t k = 0; k < kfs_.size(); ++k) {
          kfs_[k].opt_pose = est_poses[k];
        }
      }
      if (!l_smp.lidar_wall_cells.empty() || !l_smp.bldg_cells.empty()) {
        microgrids_.push_back(std::move(l_smp));
      }
    }

    // Update lightweight visual anchor cache so camera enqueue never touches state_mtx_
    {
      std::lock_guard<std::mutex> alk(anchor_mtx_);
      vis_anchor_kf_id_ = kf_id;
      vis_anchor_odom_ = lf.odom;
    }
    mapping_active_for_vis_.store(true, std::memory_order_release);

    // Update live map->odom TF
    Pose6D map_to_odom = kfs_.back().opt_pose.compose(kfs_.back().odom_pose.inverse());
    {
      std::lock_guard<std::mutex> olk(odom_mtx_);
      T_map_odom_ = map_to_odom;
      has_map_to_odom_ = true;
    }
    if (preview_seq_.load(std::memory_order_relaxed) == 0) {
      preview_cv_.notify_one();
    }

    // Check 5m BTC step (OUTSIDE state_mtx_)
    bool at_btc_step = (scan_ring_.size() >= 20) &&
        (last_btc_kf_id_ < 0 ||
         (kfs_[kf_id].opt_pose.t.head<2>() - kfs_[last_btc_kf_id_].opt_pose.t.head<2>()).norm() >= 5.0);
    if (at_btc_step) {
      int32_t prev_btc_kf = last_btc_kf_id_;
      last_btc_kf_id_ = kf_id;

      // 1) Online loop check (Q=5) — heavy BTC/ICP outside state_mtx_, brief commit inside commit_loop
      run_online_loop_check(kf_id, lf);

      // 2) P0-3 spatial grid (5m) + yaw (>=60 deg, max 2/cell) DB insertion
      const auto& wp = kfs_[kf_id].opt_pose;
      uint64_t gkey = p03_grid_key(wp.t.x(), wp.t.y(), 5.0);
      double yaw_deg = yaw_of(wp.R) * 180.0 / M_PI;
      auto& yaws = p03_grid_yaws_[gkey];
      bool skip = false;
      if (static_cast<int>(yaws.size()) >= 2) {
        skip = true;
      } else {
        for (double py : yaws) {
          if (std::fabs(wrap_deg_180(yaw_deg - py)) < 60.0) {
            skip = true;
            break;
          }
        }
      }
      if (!skip) {
        yaws.push_back(yaw_deg);
        BtcLocalEntry be = build_btc_entry(kf_id, prev_btc_kf);
        int32_t db_id = be.db_id;
        {
          std::lock_guard<std::mutex> slk(state_mtx_);
          btc_entries_.push_back(std::move(be));
          kfs_[kf_id].btc_db_id = db_id;
        }
      }
    }
  }

  BtcLocalEntry build_btc_entry(int32_t kf_id, int32_t prev_btc_kf) {
    pcl::PointCloud<pcl::PointXYZI>::Ptr db_cloud;
    Eigen::Matrix3d R_level;
    build_window_local_cloud(scan_ring_, std::min<size_t>(20, scan_ring_.size()), db_cloud, nullptr, R_level);
    int32_t db_id = static_cast<int32_t>(btc_entries_.size());
    std::vector<BTC> btcs;
    online_btc_->GenerateBtcDescs(db_cloud, db_id, btcs);
    online_btc_->AddBtcDescs(btcs);

    // Accumulate 0.20m submap over the 5m segment into this BTC KF's gravity-leveled L_k (for compact persistence!)
    Eigen::Matrix3d R_W_Lc; Eigen::Vector3d t_W_Lc;
    kf_local_to_world_tf(kfs_[kf_id], kfs_[kf_id].opt_pose, R_W_Lc, t_W_Lc);
    Eigen::Matrix3d R_Lc_W = R_W_Lc.transpose();
    int32_t start_k = (prev_btc_kf >= 0) ? (prev_btc_kf + 1) : old_kf_count_;
    start_k = std::max<int32_t>(start_k, old_kf_count_);
    std::vector<Eigen::Vector3f> seg_raw;
    for (int32_t k = start_k; k <= kf_id; ++k) {
      if (kfs_[k].session_id != current_session_id_) continue;
      Eigen::Matrix3d R_W_Lk; Eigen::Vector3d t_W_Lk;
      kf_local_to_world_tf(kfs_[k], kfs_[k].opt_pose, R_W_Lk, t_W_Lk);
      Eigen::Matrix3d R_rel = R_Lc_W * R_W_Lk;
      Eigen::Vector3d t_rel = R_Lc_W * (t_W_Lk - t_W_Lc);
      for (const auto& p : kfs_[k].local_submap_02m) {
        Eigen::Vector3d q = R_rel * p.cast<double>() + t_rel;
        seg_raw.emplace_back(static_cast<float>(q.x()), static_cast<float>(q.y()), static_cast<float>(q.z()));
      }
    }

    BtcLocalEntry be;
    be.db_id = db_id;
    be.kf_id = kf_id;
    be.session_id = current_session_id_;
    be.planes_local = online_btc_->plane_cloud_vec_.back();
    be.bins_local = online_btc_->history_binary_list_.back();
    be.submap_02m_local = voxel_downsample(seg_raw, 0.20f);
    return be;
  }

  void mapping_worker_loop() {
    while (running_.load()) {
      LidarFrame lf;
      {
        std::unique_lock<std::mutex> lk(lidar_q_mtx_);
        lidar_cv_.wait_for(lk, std::chrono::milliseconds(50), [&]() {
          return !running_.load() || !lidar_queue_.empty();
        });
        if (!running_.load()) break;
        if (lidar_queue_.empty()) continue;
        lf = std::move(lidar_queue_.front());
        lidar_queue_.pop_front();
        mapping_busy_.store(true);
      }

      if (!finalizing_.load()) {
        scan_ring_.push_back(lf);
        while (scan_ring_.size() > 25) scan_ring_.pop_front();

        std::string cur_phase;
        {
          std::lock_guard<std::mutex> slk(state_mtx_);
          cur_phase = phase_;
        }
        if (cur_phase == "continue_waiting_lock") {
          process_continue_stage_a(lf);
        } else if (cur_phase == "mapping") {
          process_mapping_frame(lf, false);
        }
      }
      mapping_busy_.store(false);
    }
  }

  void visual_worker_loop() {
    while (running_.load()) {
      VisualJob job;
      {
        std::unique_lock<std::mutex> lk(visual_q_mtx_);
        visual_cv_.wait_for(lk, std::chrono::milliseconds(100), [&]() {
          return !running_.load() || !visual_queue_.empty();
        });
        if (!running_.load()) break;
        if (visual_queue_.empty()) continue;
        job = std::move(visual_queue_.front());
        visual_queue_.pop_front();
        visual_busy_.store(true);
      }

      if (!finalizing_.load() && seg_client_.is_configured()) {
        cv::Mat sem6;
        bool ok = seg_client_.infer(job.bgr, sem6);
        segformer_ok_.store(ok);
        if (ok) {
          Eigen::Matrix3d R_level_base = gravity_level_rot(job.odom.R) * job.odom.R;
          MicrogridSample smp = build_local_microgrid_v2(
              job.depth, sem6, job.cam,
              extrinsics_.R_base_cam, extrinsics_.t_base_cam,
              R_level_base, nullptr, 0.10f, 10.0f, 1);
          smp.session_id = current_session_id_;
          smp.anchor_kf_id = job.anchor_kf_id;

          // Compute relative XY & yaw in anchor_kf's gravity-leveled frame
          double kyaw = yaw_of(job.anchor_odom.R);
          double syaw = yaw_of(job.odom.R);
          double dx = job.odom.t.x() - job.anchor_odom.t.x();
          double dy = job.odom.t.y() - job.anchor_odom.t.y();
          double ck = std::cos(kyaw), sk = std::sin(kyaw);
          smp.rel_x = static_cast<float>(ck * dx + sk * dy);
          smp.rel_y = static_cast<float>(-sk * dx + ck * dy);
          smp.rel_yaw = static_cast<float>(wrap_pi(syaw - kyaw));

          if (!smp.sem_cells.empty()) {
            std::lock_guard<std::mutex> slk(state_mtx_);
            microgrids_.push_back(std::move(smp));
            visual_samples_count_++;
          }
          diag_vis_done_.fetch_add(1, std::memory_order_relaxed);
        }
      }
      visual_busy_.store(false);
    }
  }

  void preview_worker_loop() {
    auto last_run = std::chrono::steady_clock::now() - std::chrono::seconds(10);
    size_t last_kfs_n = 0;
    size_t last_smps_n = 0;

    while (running_.load()) {
      if (finalizing_.load()) {
        std::unique_lock<std::mutex> lk(preview_mtx_);
        preview_cv_.wait_for(lk, std::chrono::milliseconds(200), [&]() {
          return !running_.load();
        });
        continue;
      }

      {
        std::unique_lock<std::mutex> lk(preview_mtx_);
        auto interval = loop_dirty_preview_.load()
                            ? std::chrono::milliseconds(1500)
                            : (preview_seq_.load(std::memory_order_relaxed) == 0
                                   ? std::chrono::milliseconds(300)
                                   : std::chrono::milliseconds(3000));
        auto now_tp = std::chrono::steady_clock::now();
        auto elapsed = now_tp - last_run;
        if (elapsed < interval) {
          preview_cv_.wait_for(lk, interval - elapsed, [&]() {
            if (!running_.load() || finalizing_.load()) return true;
            if (preview_seq_.load(std::memory_order_relaxed) == 0 &&
                mapping_active_for_vis_.load(std::memory_order_acquire)) {
              return true;
            }
            auto cur_int = loop_dirty_preview_.load()
                               ? std::chrono::milliseconds(1500)
                               : std::chrono::milliseconds(3000);
            return (std::chrono::steady_clock::now() - last_run) >= cur_int;
          });
        }
      }
      if (!running_.load()) break;

      preview_busy_.store(true);
      if (!finalizing_.load()) {
        bool was_dirty = loop_dirty_preview_.exchange(false);
        uint64_t p_ver = prior_pose_ver_.load(std::memory_order_acquire);
        uint64_t c_ver = cur_pose_ver_.load(std::memory_order_acquire);

        std::vector<Pose6D> poses;
        std::vector<int> sess;
        std::vector<MicrogridSample> smps_copy;
        size_t total_smps_now = 0;
        int cur_sid = 0;
        enum class PreviewAction { kNone, kDelta, kRebuildCur, kRebuildAll };
        PreviewAction action = PreviewAction::kNone;

        {
          std::lock_guard<std::mutex> slk(state_mtx_);
          if (phase_ == "mapping" && !kfs_.empty()) {
            if (preview_seq_.load(std::memory_order_relaxed) == 0 || was_dirty ||
                kfs_.size() != last_kfs_n || microgrids_.size() != last_smps_n) {
              cur_sid = current_session_id_;
              total_smps_now = microgrids_.size();
              poses.reserve(kfs_.size());
              sess.reserve(kfs_.size());
              for (const auto& k : kfs_) {
                poses.push_back(k.opt_pose);
                sess.push_back(k.session_id);
              }
              if (preview_cache_.needs_prior_rebuild(cur_sid, p_ver, poses)) {
                smps_copy = microgrids_;
                action = PreviewAction::kRebuildAll;
              } else if (preview_cache_.needs_current_rebuild(
                             cur_sid, p_ver, c_ver, poses, poses.size(), total_smps_now)) {
                smps_copy.reserve(total_smps_now / 2 + 64);
                for (const auto& s : microgrids_) {
                  if (s.session_id == cur_sid) smps_copy.push_back(s);
                }
                action = PreviewAction::kRebuildCur;
              } else {
                // O(delta) fast path: copy ONLY newly added samples since last preview!
                size_t start_idx = preview_cache_.ingested_sample_count();
                if (start_idx < total_smps_now) {
                  smps_copy.assign(microgrids_.begin() + start_idx, microgrids_.end());
                }
                action = PreviewAction::kDelta;
              }
            }
          }
        }

        if (action != PreviewAction::kNone && !finalizing_.load()) {
          auto t0 = std::chrono::steady_clock::now();
          if (action == PreviewAction::kRebuildAll) {
            preview_cache_.rebuild_all(poses, sess, smps_copy, cur_sid, p_ver, c_ver);
          } else if (action == PreviewAction::kRebuildCur) {
            preview_cache_.rebuild_current_session(poses, sess, smps_copy, cur_sid, c_ver);
          } else {
            preview_cache_.ingest_delta(poses, sess, smps_copy, total_smps_now, cur_sid);
          }
          auto dm = preview_cache_.render_preview();
          if (!finalizing_.load()) {
            int seq = ++preview_seq_;
            write_live_preview_atomic(dm, staging_dir_, seq);
            last_kfs_n = poses.size();
            last_smps_n = total_smps_now;
          }
          int64_t us = std::chrono::duration_cast<std::chrono::microseconds>(
                           std::chrono::steady_clock::now() - t0).count();
          diag_last_preview_us_.store(us, std::memory_order_relaxed);
          int64_t prev_max = diag_max_preview_us_.load(std::memory_order_relaxed);
          while (us > prev_max &&
                 !diag_max_preview_us_.compare_exchange_weak(prev_max, us, std::memory_order_relaxed)) {}
        }
        last_run = std::chrono::steady_clock::now();
      }
      preview_busy_.store(false);
    }
  }

  void publish_status() {
    std::string ph, msg;
    int nk = 0, nb = 0, nl = 0, dlh = 0, seq = 0;
    double trv = 0.0;
    {
      std::lock_guard<std::mutex> slk(state_mtx_);
      ph = phase_;
      msg = status_message_;
      nk = static_cast<int>(kfs_.size());
      nb = static_cast<int>(btc_entries_.size());
      nl = total_loops_;
      dlh = double_lock_hits_;
      seq = preview_seq_.load();
    }
    {
      std::lock_guard<std::mutex> olk(odom_mtx_);
      trv = total_odom_travel_m_;
    }
    nlohmann::json j = {
        {"phase", ph},
        {"seq", seq},
        {"kfs", nk},
        {"btc_kfs", nb},
        {"loops", nl},
        {"travel_m", trv},
        {"double_lock_hits", dlh},
        {"segformer_ok", segformer_ok_.load()},
        {"message", msg}
    };
    std_msgs::msg::String s;
    s.data = j.dump();
    pub_status_->publish(s);

    // Lightweight periodic field performance diagnostics every 30 s
    auto now_tp = std::chrono::steady_clock::now();
    double diag_dt_s = std::chrono::duration<double>(now_tp - diag_last_log_tp_).count();
    if (diag_dt_s >= 30.0) {
      diag_last_log_tp_ = now_tp;
      uint64_t enq = diag_vis_enq_.exchange(0, std::memory_order_relaxed);
      uint64_t done = diag_vis_done_.exchange(0, std::memory_order_relaxed);
      uint64_t enq_mot = diag_vis_enq_motion_.exchange(0, std::memory_order_relaxed);
      uint64_t enq_hb = diag_vis_enq_hb_.exchange(0, std::memory_order_relaxed);
      uint64_t enq_reloc = diag_vis_enq_reloc_.exchange(0, std::memory_order_relaxed);
      int64_t last_prev_us = diag_last_preview_us_.load(std::memory_order_relaxed);
      int64_t max_prev_us = diag_max_preview_us_.exchange(0, std::memory_order_relaxed);
      int64_t max_odom_us = diag_max_odom_gap_us_.exchange(0, std::memory_order_relaxed);
      RCLCPP_INFO(get_logger(),
                  "[perf_diag 30s] vis_enq_hz=%.2f (mot=%lu hb=%lu reloc=%lu) vis_done_hz=%.2f preview_ms=%.1f (max=%.1f) max_odom_cb_gap_ms=%.1f",
                  static_cast<double>(enq) / diag_dt_s,
                  static_cast<unsigned long>(enq_mot),
                  static_cast<unsigned long>(enq_hb),
                  static_cast<unsigned long>(enq_reloc),
                  static_cast<double>(done) / diag_dt_s,
                  static_cast<double>(last_prev_us) * 1e-3,
                  static_cast<double>(max_prev_us) * 1e-3,
                  static_cast<double>(max_odom_us) * 1e-3);
    }
  }

  void on_finalize(
      const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> resp) {
    auto t_fin0 = std::chrono::steady_clock::now();

    // Validate state
    {
      std::lock_guard<std::mutex> slk(state_mtx_);
      if (phase_ == "continue_waiting_lock") {
        resp->success = false;
        resp->message = "Cannot finalize continue mapping before Stage A Double-Lock confirms";
        return;
      }
      if (kfs_.empty()) {
        resp->success = false;
        resp->message = "No keyframes collected; cannot finalize empty map";
        return;
      }
      phase_ = "finalizing";
      status_message_ = "正在执行全局 GNC-LM 优化并导出地图包...";
    }
    finalizing_.store(true);
    mapping_active_for_vis_.store(false, std::memory_order_release);
    preview_cv_.notify_all();
    publish_status();

    // Wait for mapping, visual, and preview worker threads to drain active work
    for (int i = 0; i < 250; ++i) {
      if (!mapping_busy_.load() && !visual_busy_.load() && !preview_busy_.load()) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    try {
      std::lock_guard<std::mutex> slk(state_mtx_);

      // Guarantee at least 1 BTC KF exists for this session even on very short smoke tests
      int last_curr_btc_idx = -1;
      for (size_t i = 0; i < btc_entries_.size(); ++i) {
        if (btc_entries_[i].session_id == current_session_id_) {
          last_curr_btc_idx = static_cast<int>(i);
        }
      }
      if (last_curr_btc_idx < 0 && !scan_ring_.empty() && !kfs_.empty()) {
        int32_t last_kf_id = kfs_.back().kf_id;
        BtcLocalEntry be = build_btc_entry(last_kf_id, -1);
        int32_t db_id = be.db_id;
        btc_entries_.push_back(std::move(be));
        kfs_[last_kf_id].btc_db_id = db_id;
        last_curr_btc_idx = static_cast<int>(btc_entries_.size()) - 1;
      } else if (last_curr_btc_idx >= 0) {
        // Fold any trailing KFs after the last BTC KF into its submap_02m_local so multi-session tile re-fusion has zero tail gap
        auto& last_be = btc_entries_[last_curr_btc_idx];
        if (last_be.kf_id < static_cast<int32_t>(kfs_.size()) - 1) {
          Eigen::Matrix3d R_W_Lc; Eigen::Vector3d t_W_Lc;
          kf_local_to_world_tf(kfs_[last_be.kf_id], kfs_[last_be.kf_id].opt_pose, R_W_Lc, t_W_Lc);
          Eigen::Matrix3d R_Lc_W = R_W_Lc.transpose();
          std::vector<Eigen::Vector3f> merged = last_be.submap_02m_local;
          for (int32_t k = last_be.kf_id + 1; k < static_cast<int32_t>(kfs_.size()); ++k) {
            if (kfs_[k].session_id != current_session_id_) continue;
            Eigen::Matrix3d R_W_Lk; Eigen::Vector3d t_W_Lk;
            kf_local_to_world_tf(kfs_[k], kfs_[k].opt_pose, R_W_Lk, t_W_Lk);
            Eigen::Matrix3d R_rel = R_Lc_W * R_W_Lk;
            Eigen::Vector3d t_rel = R_Lc_W * (t_W_Lk - t_W_Lc);
            for (const auto& p : kfs_[k].local_submap_02m) {
              Eigen::Vector3d q = R_rel * p.cast<double>() + t_rel;
              merged.emplace_back(static_cast<float>(q.x()), static_cast<float>(q.y()), static_cast<float>(q.z()));
            }
          }
          last_be.submap_02m_local = voxel_downsample(merged, 0.20f);
        }
      }

      // 1. Run Batch GTSAM GNC-LM (or LM if 0 loop factors)
      auto t_gnc0 = std::chrono::steady_clock::now();
      gtsam::Values init_vals;
      for (size_t k = 0; k < kfs_.size(); ++k) {
        init_vals.insert(X(k), to_gtsam(kfs_[k].opt_pose));
      }
      gtsam::Values opt_vals;
      int gnc_inliers = 0;
      if (known_inliers_.size() < batch_graph_.size()) {
        gtsam::LevenbergMarquardtParams lm_p;
        lm_p.setMaxIterations(100);
        gtsam::GncParams<gtsam::LevenbergMarquardtParams> gnc_p(lm_p);
        gnc_p.setLossType(gtsam::GncLossType::TLS);
        gnc_p.setKnownInliers(known_inliers_);
        gtsam::GncOptimizer<gtsam::GncParams<gtsam::LevenbergMarquardtParams>> gnc(batch_graph_, init_vals, gnc_p);
        gnc.setInlierCostThresholdsAtProbability(0.99);
        opt_vals = gnc.optimize();
        auto w = gnc.getWeights();
        for (int idx = 0; idx < w.size(); ++idx) {
          if (w(idx) > 0.5) gnc_inliers++;
        }
      } else {
        gtsam::LevenbergMarquardtParams lm_p;
        lm_p.setMaxIterations(50);
        gtsam::LevenbergMarquardtOptimizer lm(batch_graph_, init_vals, lm_p);
        opt_vals = lm.optimize();
        gnc_inliers = static_cast<int>(batch_graph_.size());
      }
      double gnc_ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t_gnc0).count();

      std::vector<Pose6D> final_poses(kfs_.size());
      std::vector<int> kf_sessions(kfs_.size());
      for (size_t k = 0; k < kfs_.size(); ++k) {
        kfs_[k].opt_pose = from_gtsam(opt_vals.at<gtsam::Pose3>(X(k)), kfs_[k].ns);
        final_poses[k] = kfs_[k].opt_pose;
        kf_sessions[k] = kfs_[k].session_id;
      }

      // Compute final_map_to_odom from latest KF (or latest odom)
      Pose6D final_map_to_odom = kfs_.back().opt_pose.compose(kfs_.back().odom_pose.inverse());
      {
        std::lock_guard<std::mutex> olk(odom_mtx_);
        T_map_odom_ = final_map_to_odom;
      }

      // Rebuild P0-3 spatial grid from GNC-LM optimal poses
      p03_grid_yaws_.clear();
      for (const auto& be : btc_entries_) {
        const auto& wp = final_poses[be.kf_id];
        p03_grid_yaws_[p03_grid_key(wp.t.x(), wp.t.y(), 5.0)].push_back(yaw_of(wp.R) * 180.0 / M_PI);
      }

      // Create output directories inside staging_dir
      std::filesystem::create_directories(staging_dir_ + "/localization/tiles");
      std::filesystem::create_directories(staging_dir_ + "/mapping_state/sessions");
      std::filesystem::create_directories(staging_dir_ + "/annotations");
      std::filesystem::create_directories(staging_dir_ + "/metrics");

      // 2. Fuse multi-session 0.10m dual map (nav_grid.pgm + nav_grid.yaml + overview_map.png)
      auto t_fuse0 = std::chrono::steady_clock::now();
      auto dm = fuse_global_dual_map(final_poses, kf_sessions, microgrids_, 0.10, 22.0, 3, /*apply_pinhole_closing=*/true);
      write_nav_grid_files(staging_dir_, dm);
      double fuse_ms = std::chrono::duration<double, std::milli>(
                           std::chrono::steady_clock::now() - t_fuse0).count();

      // 3. Rigid-transform btc_map.bin export (< 15 ms!)
      auto t_btc0 = std::chrono::steady_clock::now();
      std::vector<Pose6D> btc_poses_w;
      std::vector<pcl::PointCloud<pcl::PointXYZINormal>::Ptr> planes_w;
      std::vector<std::vector<BinaryDescriptor>> bins_w;
      btc_poses_w.reserve(btc_entries_.size());
      planes_w.reserve(btc_entries_.size());
      bins_w.reserve(btc_entries_.size());
      for (const auto& be : btc_entries_) {
        const auto& kf = kfs_[be.kf_id];
        Eigen::Matrix3d R_W_L; Eigen::Vector3d t_W_L;
        kf_local_to_world_tf(kf, final_poses[be.kf_id], R_W_L, t_W_L);
        btc_poses_w.push_back(final_poses[be.kf_id]);

        pcl::PointCloud<pcl::PointXYZINormal>::Ptr pw(new pcl::PointCloud<pcl::PointXYZINormal>());
        if (be.planes_local) {
          pw->resize(be.planes_local->size());
          for (size_t i = 0; i < be.planes_local->size(); ++i) {
            const auto& sp = be.planes_local->points[i];
            Eigen::Vector3d p = R_W_L * Eigen::Vector3d(sp.x, sp.y, sp.z) + t_W_L;
            Eigen::Vector3d n = R_W_L * Eigen::Vector3d(sp.normal_x, sp.normal_y, sp.normal_z);
            pcl::PointXYZINormal tp;
            tp.x = static_cast<float>(p.x()); tp.y = static_cast<float>(p.y()); tp.z = static_cast<float>(p.z());
            tp.normal_x = static_cast<float>(n.x()); tp.normal_y = static_cast<float>(n.y()); tp.normal_z = static_cast<float>(n.z());
            pw->points[i] = tp;
          }
        }
        planes_w.push_back(pw);

        std::vector<BinaryDescriptor> bw = be.bins_local;
        for (auto& b : bw) b.location_ = R_W_L * b.location_ + t_W_L;
        bins_w.push_back(std::move(bw));
      }
      save_compact_map_world(staging_dir_ + "/localization/btc_map.bin",
                             btc_poses_w, planes_w, bins_w, 5.0f, 20);
      double btc_exp_ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - t_btc0).count();

      // 4. Fuse static 0.20m world cloud -> 20-NN PCA normals (nanoflann+TBB) -> export 50m T8BS tiles
      // In continue mode, reuse untouched clean prior tiles and rebuild ONLY dirty tiles (+2m normal halo)!
      auto t_tile0 = std::chrono::steady_clock::now();
      constexpr float kTileSize = 50.0f;
      constexpr float kHaloM = 2.0f;
      const std::string prior_tiles_dir = source_map_dir_ + "/localization/tiles";
      const bool can_incremental_tiles =
          (mode_ == "continue" && !source_map_dir_.empty() &&
           std::filesystem::exists(prior_tiles_dir + "/tile_index.json") &&
           old_opt_poses_.size() >= static_cast<size_t>(old_kf_count_));

      TileExportSummary tile_sum;
      if (can_incremental_tiles) {
        std::unordered_set<int64_t> dirty_keys;
        auto mark_pt_dirty = [&](float wx, float wy) {
          int32_t ix0 = static_cast<int32_t>(std::floor((wx - kHaloM) / kTileSize));
          int32_t ix1 = static_cast<int32_t>(std::floor((wx + kHaloM) / kTileSize));
          int32_t iy0 = static_cast<int32_t>(std::floor((wy - kHaloM) / kTileSize));
          int32_t iy1 = static_cast<int32_t>(std::floor((wy + kHaloM) / kTileSize));
          for (int32_t ix = ix0; ix <= ix1; ++ix) {
            for (int32_t iy = iy0; iy <= iy1; ++iy) {
              dirty_keys.insert(tile_key(ix, iy));
            }
          }
        };

        // Mark all tiles touched by current session KFs
        for (const auto& kf : kfs_) {
          if (kf.session_id != current_session_id_ || kf.local_submap_02m.empty()) continue;
          Eigen::Matrix3d R_W_L; Eigen::Vector3d t_W_L;
          kf_local_to_world_tf(kf, final_poses[kf.kf_id], R_W_L, t_W_L);
          for (const auto& p : kf.local_submap_02m) {
            Eigen::Vector3d pw = R_W_L * p.cast<double>() + t_W_L;
            mark_pt_dirty(static_cast<float>(pw.x()), static_cast<float>(pw.y()));
          }
        }

        // Mark tiles touched by any prior BTC KF whose optimized pose moved >= 2cm or >= 0.1deg
        for (const auto& be : btc_entries_) {
          if (be.session_id >= current_session_id_ || be.submap_02m_local.empty()) continue;
          if (be.kf_id < 0 || static_cast<size_t>(be.kf_id) >= old_opt_poses_.size()) continue;
          double dt = (final_poses[be.kf_id].t - old_opt_poses_[be.kf_id].t).norm();
          double dr = rot_err_deg(final_poses[be.kf_id].R, old_opt_poses_[be.kf_id].R);
          if (dt < 0.02 && dr < 0.10) continue;
          Eigen::Matrix3d R_old, R_new;
          Eigen::Vector3d t_old, t_new;
          kf_local_to_world_tf(kfs_[be.kf_id], old_opt_poses_[be.kf_id], R_old, t_old);
          kf_local_to_world_tf(kfs_[be.kf_id], final_poses[be.kf_id], R_new, t_new);
          for (const auto& p : be.submap_02m_local) {
            Eigen::Vector3d p0 = R_old * p.cast<double>() + t_old;
            Eigen::Vector3d p1 = R_new * p.cast<double>() + t_new;
            mark_pt_dirty(static_cast<float>(p0.x()), static_cast<float>(p0.y()));
            mark_pt_dirty(static_cast<float>(p1.x()), static_cast<float>(p1.y()));
          }
        }

        auto in_dirty_halo = [&](float wx, float wy) -> bool {
          int32_t ix0 = static_cast<int32_t>(std::floor((wx - kHaloM) / kTileSize));
          int32_t ix1 = static_cast<int32_t>(std::floor((wx + kHaloM) / kTileSize));
          int32_t iy0 = static_cast<int32_t>(std::floor((wy - kHaloM) / kTileSize));
          int32_t iy1 = static_cast<int32_t>(std::floor((wy + kHaloM) / kTileSize));
          for (int32_t ix = ix0; ix <= ix1; ++ix) {
            for (int32_t iy = iy0; iy <= iy1; ++iy) {
              if (dirty_keys.count(tile_key(ix, iy))) return true;
            }
          }
          return false;
        };

        // Precompute dirty tile bounding box for fast rejection of distant prior BTC KFs
        float dirty_xmin = 1e9f, dirty_xmax = -1e9f, dirty_ymin = 1e9f, dirty_ymax = -1e9f;
        for (int64_t k : dirty_keys) {
          int32_t ix = static_cast<int32_t>(k >> 32);
          int32_t iy = static_cast<int32_t>(k & 0xFFFFFFFFLL);
          dirty_xmin = std::min(dirty_xmin, ix * kTileSize - 70.0f);
          dirty_xmax = std::max(dirty_xmax, (ix + 1) * kTileSize + 70.0f);
          dirty_ymin = std::min(dirty_ymin, iy * kTileSize - 70.0f);
          dirty_ymax = std::max(dirty_ymax, (iy + 1) * kTileSize + 70.0f);
        }

        std::vector<Eigen::Vector3f> dirty_raw;
        dirty_raw.reserve(dirty_keys.size() * 60000 + 4096);
        if (!dirty_keys.empty()) {
          for (const auto& be : btc_entries_) {
            if (be.session_id >= current_session_id_ || be.submap_02m_local.empty()) continue;
            const auto& tp = final_poses[be.kf_id].t;
            if (tp.x() < dirty_xmin || tp.x() > dirty_xmax || tp.y() < dirty_ymin || tp.y() > dirty_ymax) {
              continue;
            }
            Eigen::Matrix3d R_W_L; Eigen::Vector3d t_W_L;
            kf_local_to_world_tf(kfs_[be.kf_id], final_poses[be.kf_id], R_W_L, t_W_L);
            for (const auto& p : be.submap_02m_local) {
              Eigen::Vector3d pw = R_W_L * p.cast<double>() + t_W_L;
              float wx = static_cast<float>(pw.x()), wy = static_cast<float>(pw.y());
              if (in_dirty_halo(wx, wy)) {
                dirty_raw.emplace_back(wx, wy, static_cast<float>(pw.z()));
              }
            }
          }
          for (const auto& kf : kfs_) {
            if (kf.session_id != current_session_id_ || kf.local_submap_02m.empty()) continue;
            Eigen::Matrix3d R_W_L; Eigen::Vector3d t_W_L;
            kf_local_to_world_tf(kf, final_poses[kf.kf_id], R_W_L, t_W_L);
            for (const auto& p : kf.local_submap_02m) {
              Eigen::Vector3d pw = R_W_L * p.cast<double>() + t_W_L;
              float wx = static_cast<float>(pw.x()), wy = static_cast<float>(pw.y());
              if (in_dirty_halo(wx, wy)) {
                dirty_raw.emplace_back(wx, wy, static_cast<float>(pw.z()));
              }
            }
          }
        }
        auto dirty_02m = voxel_downsample(dirty_raw, 0.20f);
        tile_sum = export_compact_tiles_incremental_from_pts(
            dirty_02m, dirty_keys, prior_tiles_dir, staging_dir_ + "/localization/tiles", kTileSize, 3, 20, kHaloM);
      } else {
        std::vector<Eigen::Vector3f> fused_raw;
        fused_raw.reserve(kfs_.size() * 2500);
        for (const auto& be : btc_entries_) {
          if (be.session_id >= current_session_id_ || be.submap_02m_local.empty()) continue;
          Eigen::Matrix3d R_W_L; Eigen::Vector3d t_W_L;
          kf_local_to_world_tf(kfs_[be.kf_id], final_poses[be.kf_id], R_W_L, t_W_L);
          for (const auto& p : be.submap_02m_local) {
            Eigen::Vector3d pw = R_W_L * p.cast<double>() + t_W_L;
            fused_raw.emplace_back(static_cast<float>(pw.x()), static_cast<float>(pw.y()), static_cast<float>(pw.z()));
          }
        }
        for (const auto& kf : kfs_) {
          if (kf.session_id != current_session_id_ || kf.local_submap_02m.empty()) continue;
          Eigen::Matrix3d R_W_L; Eigen::Vector3d t_W_L;
          kf_local_to_world_tf(kf, final_poses[kf.kf_id], R_W_L, t_W_L);
          for (const auto& p : kf.local_submap_02m) {
            Eigen::Vector3d pw = R_W_L * p.cast<double>() + t_W_L;
            fused_raw.emplace_back(static_cast<float>(pw.x()), static_cast<float>(pw.y()), static_cast<float>(pw.z()));
          }
        }
        auto fused_02m = voxel_downsample(fused_raw, 0.20f);
        tile_sum = export_compact_tiles_from_pts(
            fused_02m, staging_dir_ + "/localization/tiles", kTileSize, 3, 20, kHaloM);
      }
      double tile_total_ms = std::chrono::duration<double, std::milli>(
                                 std::chrono::steady_clock::now() - t_tile0).count();

      // 5. Keyframes CSV & extrinsics.yaml
      write_keyframes_csv(staging_dir_ + "/localization/keyframes.csv", kfs_);
      if (!extrinsics_path_.empty() && std::filesystem::exists(extrinsics_path_)) {
        std::string ext_dst = staging_dir_ + "/localization/extrinsics.yaml";
        if (!std::filesystem::exists(ext_dst) || !std::filesystem::equivalent(extrinsics_path_, ext_dst)) {
          std::filesystem::copy_file(extrinsics_path_, ext_dst,
                                     std::filesystem::copy_options::overwrite_existing);
        }
      }

      // 6. Persist mapping_state (pose_graph.bin, p03_grid_state.json, sessions/s*_microgrids.zst, s*_btc_locals.zst)
      int new_session_count = current_session_id_ + 1;
      PoseGraphDisk pg_out;
      pg_out.session_count = new_session_count;
      pg_out.map_version = next_map_version_;
      pg_out.kfs = kfs_;
      pg_out.edges = edges_;
      save_pose_graph_bin(staging_dir_ + "/mapping_state/pose_graph.bin", pg_out);
      save_p03_grid_json(staging_dir_ + "/mapping_state/p03_grid_state.json", p03_grid_yaws_);

      // Hard-link (or copy across filesystems) prior sessions' compressed files
      for (int sid = 0; sid < current_session_id_; ++sid) {
        std::string tag = session_tag(sid);
        for (const std::string& suf : {"_microgrids.zst", "_btc_locals.zst"}) {
          std::string src = source_map_dir_ + "/mapping_state/sessions/" + tag + suf;
          std::string dst = staging_dir_ + "/mapping_state/sessions/" + tag + suf;
          hard_link_or_copy_file(src, dst);
        }
      }
      // Deduplicate overlapping 0.20m submaps across adjacent BTC KFs within current session
      auto [btc_pts_before, btc_pts_after] = deduplicate_session_btc_submaps(
          btc_entries_, kfs_, final_poses, current_session_id_, 0.20f);

      // Write current session's compact BTCMGV03 microgrids & BTCLOC03 BTC locals
      std::string cur_tag = session_tag(current_session_id_);
      save_session_microgrids_zst(
          staging_dir_ + "/mapping_state/sessions/" + cur_tag + "_microgrids.zst",
          microgrids_, current_session_id_);
      save_session_btc_locals_zst(
          staging_dir_ + "/mapping_state/sessions/" + cur_tag + "_btc_locals.zst",
          btc_entries_, current_session_id_);

      // 7. Annotations (auto-transform on continue mode, empty valid YAML on new mode)
      std::string ver_str = "v" + std::to_string(next_map_version_);
      std::string src_ann = (mode_ == "continue" && !source_map_dir_.empty())
                                ? (source_map_dir_ + "/annotations/annotations.yaml")
                                : "";
      write_or_transform_annotations_yaml(
          staging_dir_ + "/annotations/annotations.yaml",
          src_ann, map_frame_, ver_str, old_opt_poses_, final_poses);

      // 8. map_meta.yaml
      write_map_meta_v2(staging_dir_, map_id_, display_name_, map_frame_,
                        next_map_version_, new_session_count, 0.10, final_map_to_odom);

      // 9. metrics/mapping_summary.json
      double total_fin_ms = std::chrono::duration<double, std::milli>(
                                std::chrono::steady_clock::now() - t_fin0).count();
      nlohmann::json summary = {
          {"bundle_schema", "outdoor_navigation.map_bundle.v2"},
          {"map_id", map_id_},
          {"display_name", display_name_},
          {"mode", mode_},
          {"map_version", ver_str},
          {"session_count", new_session_count},
          {"total_kfs", kfs_.size()},
          {"session_kfs", session_kf_count_},
          {"btc_kfs", btc_entries_.size()},
          {"loops_confirmed", total_loops_},
          {"gnc_inlier_factors", gnc_inliers},
          {"visual_samples_session", visual_samples_count_},
          {"microgrid_samples_total", microgrids_.size()},
          {"free_m2", dm.free_m2},
          {"occ_m2", dm.occ_m2},
          {"dyn_only_m2", dm.dyn_only_m2},
          {"grid_width", dm.width},
          {"grid_height", dm.height},
          {"tile_count", tile_sum.tile_count},
          {"tile_reused_count", tile_sum.reused_tile_count},
          {"tile_rebuilt_count", tile_sum.rebuilt_tile_count},
          {"tile_points", tile_sum.total_pts},
          {"tile_zstd_bytes", tile_sum.zstd_bytes_total},
          {"btc_submap_pts_before_dedup", btc_pts_before},
          {"btc_submap_pts_after_dedup", btc_pts_after},
          {"preview_prior_rebuilds", preview_cache_.prior_rebuild_count()},
          {"preview_cur_rebuilds", preview_cache_.cur_rebuild_count()},
          {"timings_ms", {
              {"gnc_lm", gnc_ms},
              {"dual_map_fuse", fuse_ms},
              {"btc_rigid_export", btc_exp_ms},
              {"tile_export_total", tile_total_ms},
              {"finalize_total", total_fin_ms}
          }}
      };
      {
        std::ofstream fm(staging_dir_ + "/metrics/mapping_summary.json");
        fm << std::setw(2) << summary << "\n";
      }

      phase_ = "finalized";
      status_message_ = "建图已封存导出完成";
      RCLCPP_INFO(get_logger(),
                  "Finalize SUCCESS in %.1f ms: %zu KFs, %zu BTC KFs, %d loops, %zu tiles (%zu pts), free=%.1f m2",
                  total_fin_ms, kfs_.size(), btc_entries_.size(), total_loops_,
                  tile_sum.tile_count, tile_sum.total_pts, dm.free_m2);

      resp->success = true;
      resp->message = "Finalized map_bundle.v2 in " + staging_dir_;
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "Finalize FAILED: %s", e.what());
      resp->success = false;
      resp->message = std::string("Finalize error: ") + e.what();
    }
    publish_status();
  }

  // Parameters
  std::string mode_;
  std::string source_map_dir_;
  std::string staging_dir_;
  std::string map_id_;
  std::string display_name_;
  std::string btc_config_;
  std::string extrinsics_path_;
  std::string segformer_socket_;
  std::string map_frame_;
  std::string odom_frame_;
  std::string base_frame_;

  ConfigSetting cfg_;
  ExtrinsicsSet extrinsics_;

  // ROS interfaces & callback groups
  rclcpp::CallbackGroup::SharedPtr cbg_lidar_;
  rclcpp::CallbackGroup::SharedPtr cbg_camera_;
  rclcpp::CallbackGroup::SharedPtr cbg_service_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_relay_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_cloud_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_rgb_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_depth_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_cam_info_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_finalize_;
  rclcpp::TimerBase::SharedPtr timer_status_;

  // Odom & TF state
  std::mutex odom_mtx_;
  std::deque<Pose6D> odom_buf_;
  Pose6D last_odom_pose_;
  bool has_odom_ = false;
  double total_odom_travel_m_ = 0.0;
  bool has_map_to_odom_ = false;
  Pose6D T_map_odom_;

  // Lightweight cached visual anchor (avoids touching state_mtx_ from camera callbacks)
  std::atomic<bool> mapping_active_for_vis_{false};
  std::mutex anchor_mtx_;
  int32_t vis_anchor_kf_id_ = -1;
  Pose6D vis_anchor_odom_;

  // Camera pairing state (zero-copy 4-slot Image::ConstSharedPtr rings)
  std::mutex cam_mtx_;
  CameraIntrinsics cam_intr_;
  std::deque<StampedImagePtr> rgb_ring_;
  std::deque<StampedImagePtr> depth_ring_;
  int64_t vis_min_dt_ns_ = 180000000LL;         // 5.0 Hz ceiling on 15 Hz camera (3*66.7ms=200ms)
  int64_t vis_stationary_dt_ns_ = 980000000LL;  // 1.0 Hz stationary heartbeat (15*66.7ms=1000ms)
  double vis_motion_dist_m_ = 0.15;
  double vis_motion_yaw_rad_ = 3.5 * M_PI / 180.0;
  bool has_last_vis_enqueued_ = false;
  int64_t last_vis_enqueued_ns_ = 0;
  Pose6D last_vis_enq_odom_;
  uint64_t last_vis_gate_epoch_ = 0;
  std::atomic<uint64_t> vis_gate_reset_epoch_{0};

  // Periodic performance diagnostics
  std::chrono::steady_clock::time_point diag_last_log_tp_;
  std::chrono::steady_clock::time_point last_odom_cb_tp_;
  bool has_last_odom_cb_tp_ = false;
  std::atomic<uint64_t> diag_vis_enq_{0};
  std::atomic<uint64_t> diag_vis_done_{0};
  std::atomic<uint64_t> diag_vis_enq_motion_{0};
  std::atomic<uint64_t> diag_vis_enq_hb_{0};
  std::atomic<uint64_t> diag_vis_enq_reloc_{0};
  std::atomic<int64_t> diag_last_preview_us_{0};
  std::atomic<int64_t> diag_max_preview_us_{0};
  std::atomic<int64_t> diag_max_odom_gap_us_{0};

  // Queues & worker threads
  std::atomic<bool> running_{false};
  std::atomic<bool> finalizing_{false};
  std::atomic<bool> mapping_busy_{false};
  std::atomic<bool> visual_busy_{false};
  std::atomic<bool> preview_busy_{false};
  std::atomic<bool> segformer_ok_{false};
  std::atomic<bool> loop_dirty_preview_{false};
  std::atomic<uint64_t> prior_pose_ver_{0};
  std::atomic<uint64_t> cur_pose_ver_{0};
  std::atomic<int> preview_seq_{0};
  IncrementalDualMapCache preview_cache_{0.20, 22.0, 24.0, 3};

  std::mutex lidar_q_mtx_;
  std::condition_variable lidar_cv_;
  std::deque<LidarFrame> lidar_queue_;
  std::thread mapping_thread_;

  std::mutex visual_q_mtx_;
  std::condition_variable visual_cv_;
  std::deque<VisualJob> visual_queue_;
  std::thread visual_thread_;
  SegformerSocketClient seg_client_;

  std::mutex preview_mtx_;
  std::condition_variable preview_cv_;
  std::thread preview_thread_;

  // Mapping worker local buffers
  std::deque<LidarFrame> scan_ring_;
  std::deque<LidarFrame> seg_scans_;
  std::deque<StageACandidate> stage_a_cands_;
  int64_t last_stage_a_ns_ = 0;
  std::vector<PendingLoop> pending_loops_;
  int32_t last_btc_kf_id_ = -1;
  double session_cum_dist_ = 0.0;
  int32_t session_kf_count_ = 0;

  // Continue-mode Stage A / old tiles
  std::unique_ptr<BtcDescManager> stage_a_btc_;
  std::vector<Pose6D> stage_a_db_poses_;
  TileLruCache prior_tiles_;
  int32_t prior_session_count_ = 0;
  int32_t old_kf_count_ = 0;
  std::vector<Pose6D> old_opt_poses_;
  int32_t handover_anchor_kf_ = -1;
  Pose6D handover_world_pose_;
  Eigen::Matrix<double, 6, 6> handover_s2_info_W_ = Eigen::Matrix<double, 6, 6>::Identity();

  // Shared mapping state (protected by state_mtx_)
  std::mutex state_mtx_;
  std::string phase_ = "mapping";
  std::string status_message_ = "初始化中";
  int32_t current_session_id_ = 0;
  int32_t next_map_version_ = 1;
  int double_lock_hits_ = 0;
  int total_loops_ = 0;
  int visual_samples_count_ = 0;

  std::vector<MappingKF> kfs_;
  std::vector<BetweenFactorRecord> edges_;
  std::vector<BtcLocalEntry> btc_entries_;
  std::vector<MicrogridSample> microgrids_;
  std::unordered_map<uint64_t, std::vector<double>> p03_grid_yaws_;

  std::unique_ptr<BtcDescManager> online_btc_;
  std::unique_ptr<gtsam::ISAM2> isam2_;
  gtsam::NonlinearFactorGraph batch_graph_;
  gtsam::GncParams<gtsam::LevenbergMarquardtParams>::IndexVector known_inliers_;
};

}  // namespace btc_slam

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<btc_slam::BtcMappingNode>();
    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 4);
    exec.add_node(node);
    exec.spin();
  } catch (const std::exception& e) {
    fprintf(stderr, "[btc_mapping_node] FATAL: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
