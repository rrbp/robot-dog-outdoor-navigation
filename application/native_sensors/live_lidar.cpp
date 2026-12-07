#include "hesai_lidar_sdk.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <atomic>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <thread>

using namespace hesai::lidar;
// JT128 remains configured as in the saved recordings: device calendar is TAI.
// This offset is explicit; it does not repair an unlocked/free-running clock.
constexpr int64_t kTaiMinusUtcSeconds = 37;
constexpr double kMaxClockOffsetS = 1.0;
constexpr double kMaxScanSpanS = 0.5;
constexpr uint32_t kSyncConfirmFrames = 3;
constexpr const char* kWorkspace = "/home/zhaolab/outdoor_navigation";
#pragma pack(push, 1)
struct Point { float x,y,z,intensity; double timestamp; uint16_t ring; };
#pragma pack(pop)

static void write_lidar_status(uint64_t count, double recent_hz, uint32_t last_points,
                               double source_utc, double host_minus_source_s,
                               bool clock_synced, uint64_t dropped_unsynced) {
  const double wall_s = std::chrono::duration<double>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  char buf[640];
  std::snprintf(
      buf, sizeof(buf),
      "{\n"
      "  \"count\": %llu,\n"
      "  \"hz\": %.2f,\n"
      "  \"last_points\": %u,\n"
      "  \"source_utc\": %.6f,\n"
      "  \"host_minus_source_s\": %.6f,\n"
      "  \"clock_synced\": %s,\n"
      "  \"dropped_unsynced\": %llu,\n"
      "  \"updated_utc\": %.6f\n"
      "}\n",
      static_cast<unsigned long long>(count), recent_hz, last_points,
      source_utc, host_minus_source_s, clock_synced ? "true" : "false",
      static_cast<unsigned long long>(dropped_unsynced), wall_s);
  try {
    std::ofstream out("lidar_live.json.tmp", std::ios::out | std::ios::trunc);
    if (out) {
      out << buf;
      out.close();
      std::error_code ec;
      std::filesystem::rename("lidar_live.json.tmp", "lidar_live.json", ec);
    }
  } catch (...) {
  }
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("nonmotion_lidar_bridge");
  auto pub = node->create_publisher<sensor_msgs::msg::PointCloud2>("/sensors/lidar/points", rclcpp::QoS(10).reliable());
  HesaiLidarSdk<LidarPointXYZICRTT> sdk;
  DriverParam param;
  param.input_param.source_type = DATA_FROM_LIDAR;
  param.input_param.device_ip_address = node->declare_parameter<std::string>("device_ip", "192.168.1.201");
  // INADDR_ANY receives the device's existing broadcast stream as well as unicast.
  param.input_param.host_ip_address = node->declare_parameter<std::string>("host_ip", "");
  param.input_param.udp_port = node->declare_parameter<int>("udp_port", 2368);
  param.input_param.use_ptc_connected = false; // Receive only; no PTC configuration or mode changes.
  param.input_param.correction_file_path = node->declare_parameter<std::string>(
      "correction_file", std::string(kWorkspace)+"/application/config/sensors/lidar_angles.csv");
  param.input_param.firetimes_path = std::string(kWorkspace)+"/third_party/hesai_sdk/correction/firetime_correction/JT128_Firetime Correction File.csv";
  param.decoder_param.distance_correction_flag = true;
  param.decoder_param.use_timestamp_type = point_cloud_timestamp;
  param.log_path = node->declare_parameter<std::string>(
      "sdk_log", std::string(kWorkspace)+"/logs/sensors/lidar_sdk.log");
  std::filesystem::create_directories(std::filesystem::path(param.log_path).parent_path());

  // Surface startup stalls explicitly when enP2p1s0 / JT128 is disconnected at launch.
  std::atomic<bool> init_done{false};
  std::thread init_watchdog([&]() {
    int waited_s = 0;
    while (!init_done.load() && rclcpp::ok()) {
      for (int i = 0; i < 10 && !init_done.load() && rclcpp::ok(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
      if (init_done.load() || !rclcpp::ok()) break;
      ++waited_s;
      if (waited_s == 3 || (waited_s > 3 && (waited_s - 3) % 5 == 0)) {
        RCLCPP_WARN(
            node->get_logger(),
            "waiting for JT128 UDP packets on port %d (%ds; device_ip=%s; check enP2p1s0 link)",
            param.input_param.udp_port, waited_s, param.input_param.device_ip_address.c_str());
      }
    }
  });

  sdk.Init(param);
  init_done.store(true);
  if (init_watchdog.joinable()) init_watchdog.join();

  std::atomic<uint64_t> frames{0};
  std::atomic<uint64_t> dropped_unsynced{0};
  int64_t last_published_start_ns = 0;
  int64_t last_candidate_start_ns = 0;
  uint32_t sync_streak = 0;
  auto win_start = std::chrono::steady_clock::now();
  uint64_t win_frames = 0;
  auto last_report = std::chrono::steady_clock::now() - std::chrono::seconds(10);
  auto last_unsync_warn = std::chrono::steady_clock::now() - std::chrono::seconds(10);

  sdk.RegRecvCallback(std::function<void(const LidarDecodedFrame<LidarPointXYZICRTT>&)>([&](const auto& frame) {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = "lidar";
    cloud.height=1; cloud.width=frame.points_num; cloud.is_bigendian=false;
    cloud.is_dense=true; cloud.point_step=sizeof(Point); cloud.row_step=cloud.width*sizeof(Point);
    const char* names[] = {"x","y","z","intensity","timestamp","ring"};
    const uint32_t offsets[] = {0,4,8,12,16,24};
    const uint8_t types[] = {7,7,7,7,8,4};
    for (int i=0;i<6;++i) { sensor_msgs::msg::PointField f; f.name=names[i]; f.offset=offsets[i]; f.datatype=types[i]; f.count=1; cloud.fields.push_back(f); }
    cloud.data.resize(cloud.row_step);
    if (frame.points_num == 0) {
      return;
    }
    int64_t start_ns=std::numeric_limits<int64_t>::max();
    int64_t end_ns=0;
    for (uint32_t i=0;i<frame.points_num;++i) {
      const auto& p=frame.points[i];
      // Only subtract TAI-UTC (37s) when device calendar is >= 37s; before PTP locks,
      // boot uptime < 37s would otherwise produce an illegal negative ROS 2 Time
      // (sec < 0 and wrapped uint32 nanosec) that crashes fastlivo_mapping & 2.5D.
      const int64_t sec_utc = (int64_t(p.timeSecond) >= kTaiMinusUtcSeconds)
          ? (int64_t(p.timeSecond) - kTaiMinusUtcSeconds)
          : int64_t(p.timeSecond);
      const int64_t ns = sec_utc * 1000000000LL + int64_t(p.timeNanosecond);
      start_ns = std::min(start_ns, ns);
      end_ns = std::max(end_ns, ns);
      Point out{p.x,p.y,p.z,float(p.intensity),double(ns)*1e-9,p.ring};
      std::memcpy(cloud.data.data()+i*sizeof(Point),&out,sizeof(out));
    }
    if (start_ns < 0) start_ns = 0;
    const double source_s = double(start_ns) * 1e-9;
    const double end_s = double(end_ns) * 1e-9;
    const double scan_span_s = end_s - source_s;
    const double host_minus_source = node->now().seconds() - source_s;
    const auto now_tp = std::chrono::steady_clock::now();

    // Hold back unlocked, PTP-transient-jump, or backward-stepping clouds so
    // fastlivo_mapping is never poisoned by non-wall-clock or non-monotonic LiDAR stamps.
    const bool stamp_valid =
        (start_ns > 0) && (end_ns >= start_ns) && (scan_span_s <= kMaxScanSpanS) &&
        (std::fabs(host_minus_source) <= kMaxClockOffsetS);
    const bool pub_monotonic = (last_published_start_ns == 0) || (start_ns > last_published_start_ns);
    if (!stamp_valid || !pub_monotonic) {
      sync_streak = 0;
      last_candidate_start_ns = 0;
      const uint64_t n_drop = ++dropped_unsynced;
      const char* reason = !stamp_valid ? "offset_or_span" : "backstep";
      const double since_warn = std::chrono::duration<double>(now_tp - last_unsync_warn).count();
      if (n_drop == 1 || since_warn >= 2.0) {
        RCLCPP_WARN(
            node->get_logger(),
            "dropping unsynced JT128 cloud (%s): source_utc=%.6f span=%.3fs host_minus_source_s=%.3f "
            "(require +/-%.1fs, span<=%.1fs, monotonic; dropped=%llu)",
            reason, source_s, scan_span_s, host_minus_source, kMaxClockOffsetS, kMaxScanSpanS,
            static_cast<unsigned long long>(n_drop));
        last_unsync_warn = now_tp;
      }
      const double since_report = std::chrono::duration<double>(now_tp - last_report).count();
      if (n_drop == 1 || since_report >= 2.0) {
        write_lidar_status(frames.load(), 0.0, cloud.width, source_s, host_minus_source, false, n_drop);
        win_frames = 0;
        win_start = now_tp;
        last_report = now_tp;
      }
      return;
    }

    if (last_candidate_start_ns > 0 && start_ns <= last_candidate_start_ns) {
      sync_streak = 1;
      last_candidate_start_ns = start_ns;
      const uint64_t n_drop = ++dropped_unsynced;
      const double since_warn = std::chrono::duration<double>(now_tp - last_unsync_warn).count();
      if (n_drop == 1 || since_warn >= 2.0) {
        RCLCPP_WARN(
            node->get_logger(),
            "dropping non-monotonic JT128 cloud during sync confirm: source_utc=%.6f host_minus_source_s=%.3f (dropped=%llu)",
            source_s, host_minus_source, static_cast<unsigned long long>(n_drop));
        last_unsync_warn = now_tp;
      }
      return;
    }
    last_candidate_start_ns = start_ns;
    if (sync_streak < kSyncConfirmFrames) {
      ++sync_streak;
      if (sync_streak < kSyncConfirmFrames) {
        return;
      }
    }

    // FAST-LIVO2 JT128 uses scan-start header plus per-point absolute UTC.
    cloud.header.stamp.sec=int32_t(start_ns/1000000000LL);
    cloud.header.stamp.nanosec=uint32_t(start_ns%1000000000LL);
    pub->publish(cloud);

    const uint64_t n_frames = ++frames;
    ++win_frames;
    if (n_frames == 1) {
      RCLCPP_INFO(
          node->get_logger(),
          "first synced cloud points=%u source_utc=%.6f host_minus_source_s=%.6f (confirm=%u dropped_unsynced=%llu)",
          cloud.width, source_s, host_minus_source, kSyncConfirmFrames,
          static_cast<unsigned long long>(dropped_unsynced.load()));
    } else if (last_published_start_ns > 0 && std::llabs(start_ns - last_published_start_ns) > 5'000'000'000LL) {
      RCLCPP_INFO(node->get_logger(), "source clock jump: %.3fs -> %.3fs (host_minus_source_s=%.3f)",
                  double(last_published_start_ns) * 1e-9, source_s, host_minus_source);
    }
    last_published_start_ns = start_ns;

    const double since_report = std::chrono::duration<double>(now_tp - last_report).count();
    if (n_frames == 1 || since_report >= 2.0) {
      const double dt_win = std::max(0.05, std::chrono::duration<double>(now_tp - win_start).count());
      const double recent_hz = (n_frames == 1) ? 0.0 : (double(win_frames) / dt_win);
      write_lidar_status(n_frames, recent_hz, cloud.width, source_s, host_minus_source, true, dropped_unsynced.load());
      win_frames = 0;
      win_start = now_tp;
      last_report = now_tp;
    }
  }));
  sdk.Start();
  RCLCPP_INFO(node->get_logger(),"receive-only native Hesai SDK; angle=%d firetime=%d",int(*sdk.lidar_ptr_->GetGeneralParser()->getCorrectionLoadFlag()),int(*sdk.lidar_ptr_->GetGeneralParser()->getFiretimeLoadFlag()));
  rclcpp::spin(node);
  sdk.Stop();
  RCLCPP_INFO(node->get_logger(),"stopped after %lu clouds",frames.load());
  rclcpp::shutdown();
}
