#include "btc_slam/btc_compact_p0.h"
#include "btc_slam/common_types.hpp"
#include "btc_slam/tile_cache.hpp"

#include <dog_nav_interfaces/msg/localization_status.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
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
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace btc_slam {

namespace {

int64_t stamp_to_ns(const builtin_interfaces::msg::Time& t) {
  return static_cast<int64_t>(t.sec) * 1000000000LL + static_cast<int64_t>(t.nanosec);
}

builtin_interfaces::msg::Time ns_to_stamp(int64_t ns) {
  builtin_interfaces::msg::Time t;
  t.sec = static_cast<int32_t>(ns / 1000000000LL);
  t.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
  return t;
}

Pose6D odom_msg_to_pose(const nav_msgs::msg::Odometry& msg) {
  Pose6D p;
  p.ns = stamp_to_ns(msg.header.stamp);
  p.t = Eigen::Vector3d(
      msg.pose.pose.position.x,
      msg.pose.pose.position.y,
      msg.pose.pose.position.z);
  Eigen::Quaterniond q(
      msg.pose.pose.orientation.w,
      msg.pose.pose.orientation.x,
      msg.pose.pose.orientation.y,
      msg.pose.pose.orientation.z);
  if (q.norm() < 1e-6) q = Eigen::Quaterniond::Identity();
  q.normalize();
  p.R = q.toRotationMatrix();
  return p;
}

struct ScanFrame {
  int64_t ns = 0;
  Pose6D odom;
  std::vector<Eigen::Vector4f> pts_body;  // already in base_link!
};

struct StageACandidate {
  int64_t ns = 0;
  double travel_m = 0.0;
  Pose6D est_world;
  Pose6D odom;
  double ov30 = 0.0;
  double rmse = 99.0;
};

}  // namespace

class BtcLocalizationNode : public rclcpp::Node {
 public:
  BtcLocalizationNode() : Node("btc_localization_node") {
    map_dir_ = declare_parameter<std::string>("map_dir", "");
    btc_config_ = declare_parameter<std::string>("btc_config", "");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    initial_map_to_odom_vec_ = declare_parameter<std::vector<double>>("initial_map_to_odom", std::vector<double>{});
    query_frames_ = std::max(1, static_cast<int>(declare_parameter<int>("query_frames", 3)));
    min_travel_m_ = declare_parameter<double>("min_travel_m", 2.0);
    double_lock_window_s_ = declare_parameter<double>("double_lock_window_s", 20.0);
    stage_b_period_s_ = declare_parameter<double>("stage_b_period_s", 1.0);

    if (btc_config_.empty()) {
      btc_config_ = "/home/zhaolab/outdoor_navigation/install/btc_slam/share/btc_slam/config/btc_jt128.yaml";
      if (!std::filesystem::exists(btc_config_)) {
        btc_config_ = "/home/zhaolab/outdoor_navigation/application/btc_slam/config/btc_jt128.yaml";
      }
    }

    // Load BTC config
    ConfigSetting cfg;
    std::string cfg_mut = btc_config_;
    load_config_setting(cfg_mut, cfg);
    cfg.skip_near_num_ = 0;
    btc_mgr_ = std::make_unique<BtcDescManager>(cfg);
    btc_mgr_->force_zup_ground_proj_ = true;
    btc_mgr_->require_upright_search_ = true;

    // Load BTC map & 50m tile index
    if (!map_dir_.empty()) {
      std::string btc_path = map_dir_ + "/localization/btc_map.bin";
      std::string tile_idx = map_dir_ + "/localization/tiles/tile_index.json";
      if (!std::filesystem::exists(btc_path)) {
        throw std::runtime_error("Missing btc_map.bin: " + btc_path);
      }
      if (!std::filesystem::exists(tile_idx)) {
        throw std::runtime_error("Missing tile_index.json: " + tile_idx);
      }
      double load_ms = load_compact_map_world(btc_path, db_kf_poses_, *btc_mgr_);
      bool tiles_ok = tile_cache_.load_index(tile_idx, 16);
      RCLCPP_INFO(get_logger(),
                  "Loaded BTC map (%zu KFs, %.1f ms) & tiles (%zu tiles, ok=%d) from %s",
                  db_kf_poses_.size(), load_ms, tile_cache_.total_available_tiles(),
                  static_cast<int>(tiles_ok), map_dir_.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "map_dir is empty; localization node running without loaded map!");
    }

    // Check optional initial_map_to_odom (7 finite values: [x,y,z,qx,qy,qz,qw])
    if (initial_map_to_odom_vec_.size() == 7) {
      bool all_finite = true;
      for (double v : initial_map_to_odom_vec_) {
        if (!std::isfinite(v)) all_finite = false;
      }
      if (all_finite) {
        Eigen::Quaterniond q(
            initial_map_to_odom_vec_[6],
            initial_map_to_odom_vec_[3],
            initial_map_to_odom_vec_[4],
            initial_map_to_odom_vec_[5]);
        if (q.norm() > 1e-6) {
          q.normalize();
          initial_seed_pose_.t = Eigen::Vector3d(
              initial_map_to_odom_vec_[0],
              initial_map_to_odom_vec_[1],
              initial_map_to_odom_vec_[2]);
          initial_seed_pose_.R = q.toRotationMatrix();
          initial_verify_pending_ = true;
          RCLCPP_INFO(get_logger(),
                      "Configured initial_map_to_odom seed (t=[%.2f, %.2f, %.2f]); will verify on first scan for instant Stage B.",
                      initial_seed_pose_.t.x(), initial_seed_pose_.t.y(), initial_seed_pose_.t.z());
        }
      }
    }

    // Publishers
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    auto latched_qos = rclcpp::QoS(1).reliable().transient_local();
    pub_state_ = create_publisher<std_msgs::msg::String>("/localization/state", latched_qos);
    pub_status_ = create_publisher<dog_nav_interfaces::msg::LocalizationStatus>("/localization/status", 10);
    pub_pose_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/localization/pose", 10);
    pub_odom_relay_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 10);

    // Subscriptions
    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
        "/lio/odom", rclcpp::QoS(50),
        std::bind(&BtcLocalizationNode::on_odom, this, std::placeholders::_1));
    sub_cloud_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/lio/cloud_deskewed", rclcpp::QoS(10),
        std::bind(&BtcLocalizationNode::on_cloud, this, std::placeholders::_1));

    // Service
    srv_clear_ = create_service<std_srvs::srv::Trigger>(
        "/localization/clear",
        std::bind(&BtcLocalizationNode::on_clear, this, std::placeholders::_1, std::placeholders::_2));

    // 5 Hz heartbeat
    timer_heartbeat_ = create_wall_timer(
        std::chrono::milliseconds(200),
        std::bind(&BtcLocalizationNode::publish_heartbeat, this));

    // Worker thread
    running_.store(true);
    worker_ = std::thread(&BtcLocalizationNode::worker_loop, this);

    publish_heartbeat();
  }

  ~BtcLocalizationNode() override {
    running_.store(false);
    cv_.notify_all();
    if (worker_.joinable()) worker_.join();
  }

 private:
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
    // Relay /lio/odom -> /odom for Nav2 & web_console compatibility
    pub_odom_relay_->publish(*msg);

    Pose6D p = odom_msg_to_pose(*msg);
    bool publish_tf = false;
    bool publish_pose = false;
    Pose6D t_map_odom_copy;

    {
      std::lock_guard<std::mutex> lk(mtx_);
      if (!odom_buf_.empty()) {
        double ds = (p.t.head<2>() - odom_buf_.back().t.head<2>()).norm();
        if (ds < 5.0) {  // guard against odom reset jump
          total_travel_m_ += ds;
        }
      }
      odom_buf_.push_back(p);
      if (odom_buf_.size() > 600) odom_buf_.pop_front();
      last_odom_ns_ = p.ns;

      if (has_map_to_odom_) {
        publish_tf = true;
        t_map_odom_copy = T_map_odom_;
        publish_pose = (nav_state_ == "OK");
      }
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

    if (publish_pose) {
      Pose6D map_body = t_map_odom_copy.compose(p);
      geometry_msgs::msg::PoseWithCovarianceStamped pose_msg;
      pose_msg.header.stamp = msg->header.stamp;
      pose_msg.header.frame_id = map_frame_;
      pose_msg.pose.pose.position.x = map_body.t.x();
      pose_msg.pose.pose.position.y = map_body.t.y();
      pose_msg.pose.pose.position.z = map_body.t.z();
      Eigen::Quaterniond q(map_body.R);
      q.normalize();
      pose_msg.pose.pose.orientation.x = q.x();
      pose_msg.pose.pose.orientation.y = q.y();
      pose_msg.pose.pose.orientation.z = q.z();
      pose_msg.pose.pose.orientation.w = q.w();
      pose_msg.pose.covariance[0] = 0.02;
      pose_msg.pose.covariance[7] = 0.02;
      pose_msg.pose.covariance[14] = 0.02;
      pose_msg.pose.covariance[21] = 0.005;
      pose_msg.pose.covariance[28] = 0.005;
      pose_msg.pose.covariance[35] = 0.005;
      pub_pose_->publish(pose_msg);
    }
  }

  void on_cloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    auto pts = extract_cloud_body(*msg);
    if (pts.empty()) return;
    int64_t ns = stamp_to_ns(msg->header.stamp);

    std::lock_guard<std::mutex> lk(mtx_);
    Pose6D odom;
    if (!lookup_odom_locked(ns, odom)) {
      if (odom_buf_.empty()) return;
      odom = odom_buf_.back();
      odom.ns = ns;
    }
    ScanFrame sf;
    sf.ns = ns;
    sf.odom = odom;
    sf.pts_body = std::move(pts);
    scan_ring_.push_back(std::move(sf));
    while (static_cast<int>(scan_ring_.size()) > std::max(query_frames_, 5)) {
      scan_ring_.pop_front();
    }
    new_scan_avail_ = true;
    cv_.notify_one();
  }

  void on_clear(
      const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> resp) {
    {
      std::lock_guard<std::mutex> lk(mtx_);
      stage_ = "STAGE_A_SEARCHING";
      nav_state_ = "NO_MATCH";
      has_map_to_odom_ = false;
      initial_verify_pending_ = false;
      stage_a_queue_.clear();
      double_lock_hits_ = 0;
      stage_b_fail_count_ = 0;
      search_travel_origin_m_ = total_travel_m_;
      last_stage_a_ns_ = 0;
      last_stage_b_ns_ = 0;
      last_stage_b_travel_m_ = total_travel_m_;
      clear_epoch_++;
    }
    RCLCPP_INFO(get_logger(), "/localization/clear called: reset to STAGE_A_SEARCHING (map & tiles kept in RAM)");
    publish_heartbeat();
    resp->success = true;
    resp->message = "Cleared localization; resumed Stage A search";
  }

  void build_query_cloud_local(
      const std::vector<ScanFrame>& frames,
      pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_out,
      std::vector<Eigen::Vector3d>& vec_out,
      Eigen::Matrix3d& R_level_out) const {
    const auto& ref = frames.back().odom;
    R_level_out = gravity_level_rot(ref.R);
    cloud_out.reset(new pcl::PointCloud<pcl::PointXYZI>());
    size_t est_pts = 0;
    for (const auto& f : frames) est_pts += f.pts_body.size();
    cloud_out->reserve(est_pts);
    vec_out.clear();
    vec_out.reserve(est_pts);
    for (const auto& f : frames) {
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
        vec_out.push_back(pl);
      }
    }
  }

  void worker_loop() {
    while (running_.load()) {
      std::vector<ScanFrame> batch;
      std::string cur_stage;
      bool do_initial_verify = false;
      Pose6D seed_pose;
      Pose6D cur_map_odom;
      double cur_travel = 0.0;
      int64_t last_a_ns = 0, last_b_ns = 0;
      double last_b_travel = 0.0;
      uint64_t epoch = 0;

      {
        std::unique_lock<std::mutex> lk(mtx_);
        cv_.wait_for(lk, std::chrono::milliseconds(100), [&]() {
          return !running_.load() || new_scan_avail_;
        });
        if (!running_.load()) break;
        if (!new_scan_avail_ || scan_ring_.empty()) continue;
        new_scan_avail_ = false;

        if (tile_cache_.empty()) continue;

        cur_stage = stage_;
        do_initial_verify = initial_verify_pending_;
        seed_pose = initial_seed_pose_;
        cur_map_odom = T_map_odom_;
        cur_travel = total_travel_m_;
        last_a_ns = last_stage_a_ns_;
        last_b_ns = last_stage_b_ns_;
        last_b_travel = last_stage_b_travel_m_;
        epoch = clear_epoch_;

        int want = do_initial_verify ? 1 : query_frames_;
        if (static_cast<int>(scan_ring_.size()) < want) continue;
        size_t start_i = scan_ring_.size() - static_cast<size_t>(want);
        batch.assign(scan_ring_.begin() + start_i, scan_ring_.end());
      }

      const auto& newest = batch.back();

      // 1. Instant post-mapping Stage B verification via initial_map_to_odom
      if (do_initial_verify) {
        pcl::PointCloud<pcl::PointXYZI>::Ptr q_cloud;
        std::vector<Eigen::Vector3d> q_vec;
        Eigen::Matrix3d R_level;
        build_query_cloud_local(batch, q_cloud, q_vec, R_level);

        Pose6D map_body_init = seed_pose.compose(newest.odom);
        Eigen::Matrix3d R_L_B = R_level * newest.odom.R;
        Eigen::Matrix3d init_R_W_L = map_body_init.R * R_L_B.transpose();
        Eigen::Vector3d init_t_W_L = map_body_init.t;

        auto s2 = run_icp_tiled_3x3(q_vec, tile_cache_, init_R_W_L, init_t_W_L, false, 15, 0.8, 3000);
        double r22 = s2.R(2, 2);
        bool ok = (s2.inlier_ratio_30cm >= 0.55) && (s2.inlier_rmse_m <= 0.18) && (r22 >= 0.90);

        std::lock_guard<std::mutex> lk(mtx_);
        if (epoch != clear_epoch_) continue;
        initial_verify_pending_ = false;
        last_ov30_ = s2.inlier_ratio_30cm;
        last_rmse_ = s2.inlier_rmse_m;
        last_lam_min_ = s2.lam_min_tt;
        last_kappa_ = s2.kappa_tt;
        last_active_tiles_ = s2.active_tiles;
        last_s2_ms_ = s2.ms;
        last_stamp_ns_ = newest.ns;

        if (ok) {
          Pose6D est_w;
          est_w.ns = newest.ns;
          est_w.R = s2.R * R_L_B;
          est_w.t = s2.t;
          T_map_odom_ = est_w.compose(newest.odom.inverse());
          has_map_to_odom_ = true;
          stage_ = "STAGE_B_TRACKING";
          nav_state_ = "OK";
          double_lock_hits_ = 2;
          stage_b_fail_count_ = 0;
          last_stage_b_ns_ = newest.ns;
          last_stage_b_travel_m_ = cur_travel;
          RCLCPP_INFO(get_logger(),
                      "initial_map_to_odom VERIFIED (ov30=%.1f%%, rmse=%.3fm, r22=%.3f, s2=%.1fms) -> STAGE_B_TRACKING!",
                      s2.inlier_ratio_30cm * 100.0, s2.inlier_rmse_m, r22, s2.ms);
        } else {
          stage_ = "STAGE_A_SEARCHING";
          nav_state_ = "NO_MATCH";
          has_map_to_odom_ = false;
          RCLCPP_WARN(get_logger(),
                      "initial_map_to_odom verify failed (ov30=%.1f%%, rmse=%.3fm, r22=%.3f); falling back to STAGE_A_SEARCHING.",
                      s2.inlier_ratio_30cm * 100.0, s2.inlier_rmse_m, r22);
        }
        continue;
      }

      // 2. Stage B Tracking (periodic 1.0 s or >= 1.5 m travel, degenerate-axis projection!)
      if (cur_stage == "STAGE_B_TRACKING") {
        double dt_s = (last_b_ns > 0) ? (static_cast<double>(newest.ns - last_b_ns) * 1e-9) : 999.0;
        double d_travel = cur_travel - last_b_travel;
        if (dt_s < stage_b_period_s_ && d_travel < 1.5) continue;

        pcl::PointCloud<pcl::PointXYZI>::Ptr q_cloud;
        std::vector<Eigen::Vector3d> q_vec;
        Eigen::Matrix3d R_level;
        build_query_cloud_local(batch, q_cloud, q_vec, R_level);

        Pose6D map_body_pred = cur_map_odom.compose(newest.odom);
        Eigen::Matrix3d R_L_B = R_level * newest.odom.R;
        Eigen::Matrix3d pred_R_W_L = map_body_pred.R * R_L_B.transpose();
        Eigen::Vector3d pred_t_W_L = map_body_pred.t;

        auto s2 = run_icp_tiled_3x3(q_vec, tile_cache_, pred_R_W_L, pred_t_W_L,
                                    /*project_degenerate_axes=*/true, 12, 0.6, 2500);
        double r22 = s2.R(2, 2);
        bool ok = (s2.inlier_ratio_30cm >= 0.40) && (s2.inlier_rmse_m <= 0.22) && (r22 >= 0.90);

        std::lock_guard<std::mutex> lk(mtx_);
        if (epoch != clear_epoch_) continue;
        last_stage_b_ns_ = newest.ns;
        last_stage_b_travel_m_ = cur_travel;
        last_ov30_ = s2.inlier_ratio_30cm;
        last_rmse_ = s2.inlier_rmse_m;
        last_lam_min_ = s2.lam_min_tt;
        last_kappa_ = s2.kappa_tt;
        last_active_tiles_ = s2.active_tiles;
        last_s2_ms_ = s2.ms;
        last_btc_ms_ = 0.0;
        last_stamp_ns_ = newest.ns;

        if (ok) {
          Pose6D est_w;
          est_w.ns = newest.ns;
          est_w.R = s2.R * R_L_B;
          est_w.t = s2.t;
          T_map_odom_ = est_w.compose(newest.odom.inverse());
          stage_b_fail_count_ = 0;
        } else {
          stage_b_fail_count_++;
          RCLCPP_WARN(get_logger(),
                      "Stage B check failed (%d/5): ov30=%.1f%%, rmse=%.3fm, r22=%.3f",
                      stage_b_fail_count_, s2.inlier_ratio_30cm * 100.0, s2.inlier_rmse_m, r22);
          if (stage_b_fail_count_ >= 5) {
            stage_ = "DEGRADED";
            nav_state_ = "DEGRADED";
            stage_a_queue_.clear();
            double_lock_hits_ = 0;
            search_travel_origin_m_ = cur_travel;
            last_stage_a_ns_ = 0;
            RCLCPP_WARN(get_logger(), "5 consecutive Stage B failures -> DEGRADED; resuming Stage A search!");
          }
        }
        continue;
      }

      // 3. Stage A Searching (or DEGRADED re-locking): 1.0 Hz Q=3 BTC + 50m 3x3 LRU Stage-2 ICP + Double-Lock
      if (db_kf_poses_.empty()) continue;
      double dt_a = (last_a_ns > 0) ? (static_cast<double>(newest.ns - last_a_ns) * 1e-9) : 999.0;
      if (dt_a < 0.95) continue;

      pcl::PointCloud<pcl::PointXYZI>::Ptr q_cloud;
      std::vector<Eigen::Vector3d> q_vec;
      Eigen::Matrix3d R_level;
      build_query_cloud_local(batch, q_cloud, q_vec, R_level);

      auto tb0 = std::chrono::steady_clock::now();
      int qid = static_cast<int>(btc_mgr_->plane_cloud_vec_.size());
      std::vector<BTC> q_btcs;
      btc_mgr_->GenerateBtcDescs(q_cloud, qid, q_btcs);

      std::pair<int, double> res(-1, 0.0);
      std::pair<Eigen::Vector3d, Eigen::Matrix3d> tf{Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity()};
      std::vector<std::pair<BTC, BTC>> mp;
      if (!q_btcs.empty()) {
        btc_mgr_->SearchLoop(q_btcs, res, tf, mp);
      }

      int mdb = res.first;
      bool coarse_ok = false;
      if (mdb >= 0 && mdb < static_cast<int>(db_kf_poses_.size())) {
        btc_mgr_->PlaneGeomrtricIcp(btc_mgr_->plane_cloud_vec_.back(),
                                    btc_mgr_->plane_cloud_vec_[mdb], tf);
        coarse_ok = (tf.second(2, 2) >= 0.85);
      }
      btc_mgr_->plane_cloud_vec_.pop_back();
      btc_mgr_->history_binary_list_.pop_back();
      double btc_ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - tb0).count();

      IcpResult s2;
      bool s2_ok = false;
      if (coarse_ok) {
        s2 = run_icp_tiled_3x3(q_vec, tile_cache_, tf.second, tf.first, false, 15, 0.8, 3000);
        double dt_s2 = (s2.t - tf.first).norm();
        double dr_s2 = rot_err_deg(s2.R, tf.second);
        s2_ok = (s2.R(2, 2) >= 0.90) && (s2.inlier_ratio_30cm >= 0.60) &&
                (s2.inlier_rmse_m <= 0.16) && (dt_s2 <= 2.5) && (dr_s2 <= 10.0);
      }

      std::lock_guard<std::mutex> lk(mtx_);
      if (epoch != clear_epoch_) continue;
      last_stage_a_ns_ = newest.ns;
      last_btc_ms_ = btc_ms;
      last_s2_ms_ = coarse_ok ? s2.ms : 0.0;
      last_stamp_ns_ = newest.ns;
      if (coarse_ok) {
        last_ov30_ = s2.inlier_ratio_30cm;
        last_rmse_ = s2.inlier_rmse_m;
        last_lam_min_ = s2.lam_min_tt;
        last_kappa_ = s2.kappa_tt;
        last_active_tiles_ = s2.active_tiles;
      }

      // Prune candidates older than double_lock_window_s_
      while (!stage_a_queue_.empty() &&
             static_cast<double>(newest.ns - stage_a_queue_.front().ns) * 1e-9 > double_lock_window_s_) {
        stage_a_queue_.pop_front();
      }

      if (s2_ok) {
        Eigen::Matrix3d R_L_B = R_level * newest.odom.R;
        Pose6D est_w;
        est_w.ns = newest.ns;
        est_w.R = s2.R * R_L_B;
        est_w.t = s2.t;

        StageACandidate cand;
        cand.ns = newest.ns;
        cand.travel_m = cur_travel;
        cand.est_world = est_w;
        cand.odom = newest.odom;
        cand.ov30 = s2.inlier_ratio_30cm;
        cand.rmse = s2.inlier_rmse_m;

        bool confirmed = false;
        for (const auto& prev : stage_a_queue_) {
          if (cand.travel_m - prev.travel_m < min_travel_m_) continue;
          Eigen::Matrix3d dR_lio = prev.odom.R.transpose() * cand.odom.R;
          Eigen::Vector3d dt_lio = prev.odom.R.transpose() * (cand.odom.t - prev.odom.t);
          Eigen::Matrix3d R_pred = prev.est_world.R * dR_lio;
          Eigen::Vector3d t_pred = prev.est_world.R * dt_lio + prev.est_world.t;
          double terr = (t_pred - cand.est_world.t).norm();
          double rerr = rot_err_deg(R_pred, cand.est_world.R);
          if (terr < 1.0 && rerr < 3.0) {
            confirmed = true;
            RCLCPP_INFO(get_logger(),
                        "Stage A Double-Lock CONFIRMED (travel=%.2fm, LIO_err=%.3fm/%.2fdeg, ov30=%.1f%%, rmse=%.3fm) -> STAGE_B_TRACKING!",
                        cand.travel_m - prev.travel_m, terr, rerr, cand.ov30 * 100.0, cand.rmse);
            break;
          }
        }
        stage_a_queue_.push_back(cand);
        if (confirmed) {
          T_map_odom_ = est_w.compose(newest.odom.inverse());
          has_map_to_odom_ = true;
          stage_ = "STAGE_B_TRACKING";
          nav_state_ = "OK";
          double_lock_hits_ = 2;
          stage_b_fail_count_ = 0;
          last_stage_b_ns_ = newest.ns;
          last_stage_b_travel_m_ = cur_travel;
          stage_a_queue_.clear();
        } else {
          double_lock_hits_ = std::min(1, static_cast<int>(stage_a_queue_.size()));
        }
      } else {
        double_lock_hits_ = stage_a_queue_.empty() ? 0 : 1;
      }
    }
  }

  void publish_heartbeat() {
    std::string nav_s, stg;
    int hits = 0, tiles = 0;
    double travel = 0.0, ov30 = 0.0, rmse = 0.0, lmin = 0.0, kap = 0.0, bms = 0.0, s2ms = 0.0;
    int64_t sns = 0;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      nav_s = nav_state_;
      stg = stage_;
      hits = double_lock_hits_;
      travel = std::max(0.0, total_travel_m_ - search_travel_origin_m_);
      ov30 = last_ov30_;
      rmse = last_rmse_;
      lmin = last_lam_min_;
      kap = last_kappa_;
      tiles = last_active_tiles_;
      bms = last_btc_ms_;
      s2ms = last_s2_ms_;
      sns = last_stamp_ns_ ? last_stamp_ns_ : last_odom_ns_;
    }

    dog_nav_interfaces::msg::LocalizationStatus status_msg;
    status_msg.stamp = (sns > 0) ? ns_to_stamp(sns) : builtin_interfaces::msg::Time(now());
    status_msg.state = nav_s;
    status_msg.score = (nav_s == "OK") ? 1.0f : 0.0f;
    pub_status_->publish(status_msg);

    nlohmann::json j = {
        {"navigation_state", nav_s},
        {"state", nav_s},
        {"stage", stg},
        {"anchor_source", "btc"},
        {"double_lock_hits", hits},
        {"travel_m", travel},
        {"ov30", ov30},
        {"rmse", rmse},
        {"deg_lambda_min", lmin},
        {"deg_kappa", kap},
        {"active_tiles", tiles},
        {"btc_ms", bms},
        {"s2_ms", s2ms},
        {"stamp_ns", sns}
    };
    std_msgs::msg::String state_msg;
    state_msg.data = j.dump();
    pub_state_->publish(state_msg);
  }

  // Parameters
  std::string map_dir_;
  std::string btc_config_;
  std::string map_frame_;
  std::string odom_frame_;
  std::string base_frame_;
  std::vector<double> initial_map_to_odom_vec_;
  int query_frames_ = 3;
  double min_travel_m_ = 2.0;
  double double_lock_window_s_ = 20.0;
  double stage_b_period_s_ = 1.0;

  // Map data (owned by worker after ctor)
  std::unique_ptr<BtcDescManager> btc_mgr_;
  std::vector<Pose6D> db_kf_poses_;
  TileLruCache tile_cache_;

  // ROS interfaces
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_state_;
  rclcpp::Publisher<dog_nav_interfaces::msg::LocalizationStatus>::SharedPtr pub_status_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pub_pose_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_relay_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_cloud_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_clear_;
  rclcpp::TimerBase::SharedPtr timer_heartbeat_;

  // Threading & shared state
  std::mutex mtx_;
  std::condition_variable cv_;
  std::atomic<bool> running_{false};
  std::thread worker_;

  std::deque<Pose6D> odom_buf_;
  std::deque<ScanFrame> scan_ring_;
  bool new_scan_avail_ = false;
  uint64_t clear_epoch_ = 0;

  std::string stage_ = "STAGE_A_SEARCHING";
  std::string nav_state_ = "NO_MATCH";
  bool has_map_to_odom_ = false;
  Pose6D T_map_odom_;
  bool initial_verify_pending_ = false;
  Pose6D initial_seed_pose_;

  std::deque<StageACandidate> stage_a_queue_;
  int double_lock_hits_ = 0;
  int stage_b_fail_count_ = 0;
  double total_travel_m_ = 0.0;
  double search_travel_origin_m_ = 0.0;
  int64_t last_stage_a_ns_ = 0;
  int64_t last_stage_b_ns_ = 0;
  double last_stage_b_travel_m_ = 0.0;

  double last_ov30_ = 0.0;
  double last_rmse_ = 0.0;
  double last_lam_min_ = 0.0;
  double last_kappa_ = 0.0;
  int last_active_tiles_ = 0;
  double last_btc_ms_ = 0.0;
  double last_s2_ms_ = 0.0;
  int64_t last_stamp_ns_ = 0;
  int64_t last_odom_ns_ = 0;
};

}  // namespace btc_slam

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<btc_slam::BtcLocalizationNode>();
    rclcpp::spin(node);
  } catch (const std::exception& e) {
    fprintf(stderr, "[btc_localization_node] FATAL: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
