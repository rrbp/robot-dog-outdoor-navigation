#pragma once

#include "btc_slam/common_types.hpp"

#include <Eigen/Dense>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace btc_slam {

// ==================== Unix Socket Client for segformer_mask_service ====================

class SegformerSocketClient {
 public:
  explicit SegformerSocketClient(std::string sock_path = "") : sock_path_(std::move(sock_path)) {}
  ~SegformerSocketClient() { close_conn(); }

  void set_socket_path(const std::string& p) {
    if (p != sock_path_) {
      close_conn();
      sock_path_ = p;
    }
  }

  bool is_configured() const { return !sock_path_.empty(); }

  void close_conn() {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  bool ensure_connected() {
    if (sock_path_.empty()) return false;
    if (fd_ >= 0) return true;
    int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) return false;

    struct timeval tv;
    tv.tv_sec = 2;
    tv.tv_usec = 0;
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    ::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    struct sockaddr_un addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    if (sock_path_.size() >= sizeof(addr.sun_path)) {
      ::close(fd);
      return false;
    }
    std::strncpy(addr.sun_path, sock_path_.c_str(), sizeof(addr.sun_path) - 1);
    if (::connect(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) != 0) {
      ::close(fd);
      return false;
    }
    fd_ = fd;
    return true;
  }

  bool infer(const cv::Mat& bgr, cv::Mat& out_sem6) {
    if (bgr.empty() || !bgr.isContinuous() || bgr.depth() != CV_8U) return false;
    for (int attempt = 0; attempt < 2; ++attempt) {
      if (!ensure_connected()) return false;
      uint32_t req_hdr[3] = {
          static_cast<uint32_t>(bgr.cols),
          static_cast<uint32_t>(bgr.rows),
          static_cast<uint32_t>(bgr.channels())};
      const size_t payload_bytes = static_cast<size_t>(bgr.cols) * bgr.rows * bgr.channels();
      if (!send_all(req_hdr, sizeof(req_hdr)) || !send_all(bgr.data, payload_bytes)) {
        close_conn();
        continue;
      }
      uint32_t resp_hdr[2] = {0, 0};
      if (!recv_all(resp_hdr, sizeof(resp_hdr))) {
        close_conn();
        continue;
      }
      if (resp_hdr[0] != static_cast<uint32_t>(bgr.cols) ||
          resp_hdr[1] != static_cast<uint32_t>(bgr.rows)) {
        close_conn();
        return false;
      }
      out_sem6.create(bgr.rows, bgr.cols, CV_8UC1);
      if (!recv_all(out_sem6.data, static_cast<size_t>(bgr.cols) * bgr.rows)) {
        close_conn();
        continue;
      }
      return true;
    }
    return false;
  }

 private:
  bool send_all(const void* data, size_t n) {
    const uint8_t* p = reinterpret_cast<const uint8_t*>(data);
    size_t sent = 0;
    while (sent < n) {
      ssize_t k = ::send(fd_, p + sent, n - sent, MSG_NOSIGNAL);
      if (k <= 0) return false;
      sent += static_cast<size_t>(k);
    }
    return true;
  }

  bool recv_all(void* data, size_t n) {
    uint8_t* p = reinterpret_cast<uint8_t*>(data);
    size_t got = 0;
    while (got < n) {
      ssize_t k = ::recv(fd_, p + got, n - got, 0);
      if (k <= 0) return false;
      got += static_cast<size_t>(k);
    }
    return true;
  }

  std::string sock_path_;
  int fd_ = -1;
};

// ==================== Split-Range 2.5D Micro-Grid Types ====================

#pragma pack(push, 1)
struct SparseSemCell {
  int16_t ix;   // local grid index relative to robot center (cell_m = 0.10)
  int16_t iy;
  uint8_t code; // 1=SEM_DYNAMIC, 2=SEM_FREE, 3=SEM_CURB_OBS, 4=SEM_STATIC_OBS, 5=RGBD_OBS
};

struct SparseXYCell {
  int16_t ix;   // local 0.10m cell index relative to robot center
  int16_t iy;
};
#pragma pack(pop)

struct MicrogridSample {
  int32_t session_id = 0;
  int32_t anchor_kf_id = 0;
  // Relative horizontal pose of this visual sample in anchor_kf's gravity-leveled frame L_k:
  // p_world_xy = Rz(kf_yaw) * (Rz(rel_yaw) * p_local_xy + [rel_x, rel_y]) + kf_t_xy
  float rel_x = 0.0f;
  float rel_y = 0.0f;
  float rel_yaw = 0.0f;
  std::vector<SparseSemCell> sem_cells;
  std::vector<SparseXYCell> lidar_wall_cells;
  std::vector<SparseXYCell> bldg_cells;
};

struct CameraIntrinsics {
  double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
  int width = 0, height = 0;
  bool valid() const { return fx > 1.0 && fy > 1.0 && width > 0 && height > 0; }
};

// Build split-range 2.5D semantic-locked micro-grid (exact C++17 port of phase0_semantic_25d_v2.py)
// aligned_depth: CV_16UC1 (millimeters) or CV_32FC1 (meters), ALREADY aligned to RGB!
// sem6_mask: CV_8UC1 from segformer_mask_service --mode semantic6:
//   0=other, 1=SEM_DYNAMIC(dilated), 2=SEM_GROUND(0,1), 3=SEM_STATIC(2..8), 4=SKY(10), 5=TERRAIN(9)
// lidar_pts_body: ALREADY in base_link (/lio/cloud_deskewed); pass nullptr if not computing LiDAR on this sample.
inline MicrogridSample build_local_microgrid_v2(
    const cv::Mat& aligned_depth,
    const cv::Mat& sem6_mask,
    const CameraIntrinsics& cam,
    const Eigen::Matrix3d& R_base_cam,
    const Eigen::Vector3d& t_base_cam,
    const Eigen::Matrix3d& R_level_base,
    const std::vector<Eigen::Vector4f>* lidar_pts_body = nullptr,
    float res = 0.10f,
    float half_m = 10.0f,
    int stride = 1) {
  MicrogridSample out;
  const int G = static_cast<int>(std::lround(2.0f * half_m / res));  // 200
  const int half_g = G / 2;                                          // 100
  const int n_cells = G * G;

  double z_gnd = -0.40;

  if (!aligned_depth.empty() && !sem6_mask.empty() && cam.valid()) {
    const int H = std::min(aligned_depth.rows, sem6_mask.rows);
    const int W = std::min(aligned_depth.cols, sem6_mask.cols);
    const bool is_u16 = (aligned_depth.type() == CV_16UC1);
    const bool is_f32 = (aligned_depth.type() == CV_32FC1);

    if (is_u16 || is_f32) {
      struct CamPt {
        float x, y, z, rng;
        uint8_t s6;
      };
      std::vector<CamPt> pts;
      pts.reserve((H / stride) * (W / stride) / 2);

      // Combine R_level_base * (R_base_cam * p_c + t_base_cam)
      const Eigen::Matrix3f R_lc = (R_level_base * R_base_cam).cast<float>();
      const Eigen::Vector3f t_lc = (R_level_base * t_base_cam).cast<float>();
      const float inv_fx = static_cast<float>(1.0 / cam.fx);
      const float inv_fy = static_cast<float>(1.0 / cam.fy);
      const float cx = static_cast<float>(cam.cx);
      const float cy = static_cast<float>(cam.cy);

      std::vector<float> gnd_near_z;
      std::vector<float> all_near_z;
      gnd_near_z.reserve(4096);
      all_near_z.reserve(4096);

      for (int v = 0; v < H; v += stride) {
        const uint8_t* srow = sem6_mask.ptr<uint8_t>(v);
        const uint16_t* du16 = is_u16 ? aligned_depth.ptr<uint16_t>(v) : nullptr;
        const float* df32 = is_f32 ? aligned_depth.ptr<float>(v) : nullptr;
        const float ry = (static_cast<float>(v) - cy) * inv_fy;
        for (int u = 0; u < W; u += stride) {
          uint8_t s6 = srow[u];
          if (s6 == 4) continue;  // SKY
          float z = is_u16 ? (static_cast<float>(du16[u]) * 0.001f) : df32[u];
          if (!std::isfinite(z) || z < 0.35f || z > 8.5f) continue;
          float rx = (static_cast<float>(u) - cx) * inv_fx;
          Eigen::Vector3f pc(rx * z, ry * z, z);
          Eigen::Vector3f pl = R_lc * pc + t_lc;
          float rng = std::hypot(pl.x(), pl.y());
          if (rng > 8.0f) continue;

          if (s6 == 2 && rng >= 0.5f && rng <= 4.5f && pl.z() > -0.9f && pl.z() < 0.1f) {
            gnd_near_z.push_back(pl.z());
          }
          if (rng >= 0.5f && rng <= 4.0f && pl.z() > -0.9f && pl.z() < 0.0f) {
            all_near_z.push_back(pl.z());
          }
          pts.push_back({pl.x(), pl.y(), pl.z(), rng, s6});
        }
      }

      if (gnd_near_z.size() >= 50) {
        size_t mid = gnd_near_z.size() / 2;
        std::nth_element(gnd_near_z.begin(), gnd_near_z.begin() + mid, gnd_near_z.end());
        z_gnd = gnd_near_z[mid];
      } else if (all_near_z.size() >= 30) {
        size_t p15 = static_cast<size_t>(all_near_z.size() * 0.15);
        std::nth_element(all_near_z.begin(), all_near_z.begin() + p15, all_near_z.end());
        z_gnd = all_near_z[p15];
      }

      std::vector<uint16_t> cnt_tot(n_cells, 0);
      std::vector<uint16_t> cnt_dyn(n_cells, 0);
      std::vector<uint16_t> cnt_gnd(n_cells, 0);
      std::vector<uint16_t> cnt_ter(n_cells, 0);
      std::vector<uint16_t> cnt_stat(n_cells, 0);
      std::vector<uint16_t> cnt_obs_h(n_cells, 0);
      std::vector<float> z_sum(n_cells, 0.0f);
      std::vector<float> r_sum(n_cells, 0.0f);
      std::vector<float> z_min(n_cells, 99.0f);
      std::vector<float> z_max(n_cells, -99.0f);

      const float inv_res = 1.0f / res;
      for (const auto& pt : pts) {
        float zr = pt.z - static_cast<float>(z_gnd);
        if (zr < -0.30f || zr > 2.20f) continue;
        int ix = static_cast<int>(std::floor((pt.x + half_m) * inv_res));
        int iy = static_cast<int>(std::floor((pt.y + half_m) * inv_res));
        if (ix < 0 || ix >= G || iy < 0 || iy >= G) continue;
        int flat = iy * G + ix;
        cnt_tot[flat]++;
        z_sum[flat] += zr;
        r_sum[flat] += pt.rng;
        if (zr < z_min[flat]) z_min[flat] = zr;
        if (zr > z_max[flat]) z_max[flat] = zr;

        if (pt.s6 == 1) {
          cnt_dyn[flat]++;
        } else {
          if (pt.s6 == 2 && pt.rng <= 6.0f) cnt_gnd[flat]++;
          if (pt.s6 == 5 && pt.rng <= 6.0f) cnt_ter[flat]++;
          if (pt.s6 == 3 && zr >= 0.10f && zr <= 1.85f && pt.rng <= 6.0f) cnt_stat[flat]++;
          if (zr >= 0.15f && zr <= 1.85f && pt.rng <= 5.0f) cnt_obs_h[flat]++;
        }
      }

      std::vector<float> z_mean(n_cells, std::numeric_limits<float>::quiet_NaN());
      std::vector<float> r_mean(n_cells, 99.0f);
      cv::Mat valid_2d(G, G, CV_32FC1, cv::Scalar(0.0f));
      cv::Mat zm_hi(G, G, CV_32FC1, cv::Scalar(-99.0f));
      cv::Mat zm_lo(G, G, CV_32FC1, cv::Scalar(99.0f));

      for (int i = 0; i < n_cells; ++i) {
        if (cnt_tot[i] >= 2) {
          z_mean[i] = z_sum[i] / static_cast<float>(cnt_tot[i]);
          r_mean[i] = r_sum[i] / static_cast<float>(cnt_tot[i]);
          if (cnt_tot[i] >= 4 && r_mean[i] <= 5.2f) {
            int iy = i / G;
            int ix = i % G;
            valid_2d.at<float>(iy, ix) = 1.0f;
            zm_hi.at<float>(iy, ix) = z_mean[i];
            zm_lo.at<float>(iy, ix) = z_mean[i];
          }
        }
      }

      cv::Mat k3 = cv::Mat::ones(3, 3, CV_8UC1);
      cv::Mat k3f = cv::Mat::ones(3, 3, CV_32FC1);
      cv::Mat nbr_cnt, hi_dil, lo_ero;
      cv::filter2D(valid_2d, nbr_cnt, CV_32F, k3f, cv::Point(-1, -1), 0.0, cv::BORDER_CONSTANT);
      cv::dilate(zm_hi, hi_dil, k3);
      cv::erode(zm_lo, lo_ero, k3);

      out.sem_cells.reserve(2048);
      for (int iy = 0; iy < G; ++iy) {
        const float* vrow = valid_2d.ptr<float>(iy);
        const float* nrow = nbr_cnt.ptr<float>(iy);
        const float* hrow = hi_dil.ptr<float>(iy);
        const float* lrow = lo_ero.ptr<float>(iy);
        for (int ix = 0; ix < G; ++ix) {
          int i = iy * G + ix;
          if (cnt_tot[i] < 2) continue;
          float rm = r_mean[i];
          float zm = z_mean[i];
          bool occ_strict = (cnt_tot[i] >= 4);
          float z_span = occ_strict ? (z_max[i] - z_min[i]) : 0.0f;
          float dz_nbr = 0.0f;
          if (vrow[ix] > 0.5f && nrow[ix] >= 4.0f) {
            dz_nbr = std::max(hrow[ix] - zm, zm - lrow[ix]);
          }

          uint8_t code = 0;
          // L1: SEM_DYNAMIC up to 8.0m
          bool m_dyn = (rm <= 5.5f && cnt_dyn[i] >= 3) ||
                       (rm > 5.5f && rm <= 8.0f && cnt_dyn[i] >= 2);
          if (m_dyn) {
            code = 1;
          } else if (rm <= 6.0f) {
            // L2: SEM_CURB_OBS (<=5.0m) & SEM_FREE (<=6.0m)
            bool occ_gnd = (rm <= 5.0f && cnt_tot[i] >= 4) ||
                           (rm > 5.0f && rm <= 6.0f && cnt_tot[i] >= 3);
            int non_dyn = static_cast<int>(cnt_tot[i]) - static_cast<int>(cnt_dyn[i]);
            bool m_gnd_dom = occ_gnd && (cnt_gnd[i] >= 3) &&
                             (static_cast<float>(cnt_gnd[i]) >= 0.45f * static_cast<float>(non_dyn));
            if (m_gnd_dom) {
              bool m_curb = (rm <= 5.0f) &&
                            (dz_nbr >= 0.11f || z_span >= 0.14f || zm >= 0.20f);
              if (m_curb) {
                code = 3;
              } else if (zm >= -0.25f && zm <= 0.18f) {
                code = 2;
              }
            }
            if (code == 0 && occ_strict) {
              // L3: SEM_STATIC_OBS (<=6.0m) & RGBD_OBS (<=5.0m)
              if (cnt_stat[i] >= 3) {
                code = 4;
              } else if (rm <= 5.0f && cnt_obs_h[i] >= 4 &&
                         static_cast<float>(cnt_ter[i]) < 0.7f * static_cast<float>(cnt_tot[i])) {
                code = 5;
              }
            }
          }

          if (code != 0) {
            out.sem_cells.push_back({static_cast<int16_t>(ix - half_g),
                                     static_cast<int16_t>(iy - half_g), code});
          }
        }
      }
    }
  }

  // L4: LiDAR static wall completion & building facades (pts already in base_link!)
  if (lidar_pts_body && !lidar_pts_body->empty()) {
    const Eigen::Matrix3f R_lb = R_level_base.cast<float>();
    const float inv_res = 1.0f / res;
    std::unordered_map<uint32_t, uint16_t> wall_cnt;
    std::unordered_set<uint32_t> bldg_set;
    wall_cnt.reserve(1024);
    bldg_set.reserve(1024);

    auto pack_xy = [](int16_t x, int16_t y) -> uint32_t {
      return (static_cast<uint32_t>(static_cast<uint16_t>(x)) << 16) |
             static_cast<uint32_t>(static_cast<uint16_t>(y));
    };

    for (const auto& pt : *lidar_pts_body) {
      Eigen::Vector3f pl = R_lb * Eigen::Vector3f(pt.x(), pt.y(), pt.z());
      float zr = pl.z() - static_cast<float>(z_gnd);
      float rng = std::hypot(pl.x(), pl.y());
      if (rng >= 0.8f && rng <= 16.0f && zr >= 0.20f && zr <= 1.80f) {
        int16_t cx = static_cast<int16_t>(std::floor(pl.x() * inv_res));
        int16_t cy = static_cast<int16_t>(std::floor(pl.y() * inv_res));
        wall_cnt[pack_xy(cx, cy)]++;
      } else if (rng >= 1.5f && rng <= 35.0f && zr >= 2.0f && zr <= 15.0f) {
        int16_t cx = static_cast<int16_t>(std::floor(pl.x() * inv_res));
        int16_t cy = static_cast<int16_t>(std::floor(pl.y() * inv_res));
        bldg_set.insert(pack_xy(cx, cy));
      }
    }
    out.lidar_wall_cells.reserve(wall_cnt.size());
    for (const auto& kv : wall_cnt) {
      if (kv.second >= 2) {
        int16_t cx = static_cast<int16_t>(kv.first >> 16);
        int16_t cy = static_cast<int16_t>(kv.first & 0xFFFF);
        out.lidar_wall_cells.push_back({cx, cy});
      }
    }
    out.bldg_cells.reserve(bldg_set.size());
    for (uint32_t k : bldg_set) {
      int16_t cx = static_cast<int16_t>(k >> 16);
      int16_t cy = static_cast<int16_t>(k & 0xFFFF);
      out.bldg_cells.push_back({cx, cy});
    }
  }

  return out;
}

// ==================== Global Dual-Map Fusion (Cross-Session Bidirectional Voting) ====================

struct DualMapResult {
  double origin_x = 0.0;
  double origin_y = 0.0;
  double resolution = 0.10;
  int width = 0;
  int height = 0;
  cv::Mat nav_pgm_topdown;      // CV_8UC1 (row 0 = max-Y, 254=free, 0=occ, 205=unk)
  cv::Mat nav_pgm_bottomup;     // CV_8UC1 (row 0 = min-Y, for ROS OccupancyGrid)
  cv::Mat overview_bgr_topdown; // CV_8UC3 (row 0 = max-Y, 1:1 aligned with nav_pgm_topdown)
  double free_m2 = 0.0;
  double occ_m2 = 0.0;
  double dyn_only_m2 = 0.0;
};

inline DualMapResult fuse_global_dual_map(
    const std::vector<Pose6D>& kf_poses,
    const std::vector<int>& kf_sessions,
    const std::vector<MicrogridSample>& samples,
    double res = 0.10,
    double margin_m = 22.0,
    int lidar_k = 3,
    bool apply_pinhole_closing = true) {
  DualMapResult out;
  out.resolution = res;
  if (kf_poses.empty()) {
    out.origin_x = -10.0;
    out.origin_y = -10.0;
    out.width = 200;
    out.height = 200;
    out.nav_pgm_bottomup = cv::Mat(out.height, out.width, CV_8UC1, cv::Scalar(205));
    out.nav_pgm_topdown = out.nav_pgm_bottomup.clone();
    out.overview_bgr_topdown = cv::Mat(out.height, out.width, CV_8UC3, cv::Scalar(42, 46, 52));
    return out;
  }

  double min_x = 1e9, max_x = -1e9, min_y = 1e9, max_y = -1e9;
  int max_sess = 0;
  for (size_t i = 0; i < kf_poses.size(); ++i) {
    min_x = std::min(min_x, kf_poses[i].t.x());
    max_x = std::max(max_x, kf_poses[i].t.x());
    min_y = std::min(min_y, kf_poses[i].t.y());
    max_y = std::max(max_y, kf_poses[i].t.y());
    if (i < kf_sessions.size()) max_sess = std::max(max_sess, kf_sessions[i]);
  }
  for (const auto& s : samples) max_sess = std::max(max_sess, static_cast<int>(s.session_id));

  min_x = std::floor(min_x - margin_m);
  max_x = std::ceil(max_x + margin_m);
  min_y = std::floor(min_y - margin_m);
  max_y = std::ceil(max_y + margin_m);

  int GW = std::max(10, static_cast<int>(std::lround((max_x - min_x) / res)));
  int GH = std::max(10, static_cast<int>(std::lround((max_y - min_y) / res)));
  // Safety cap against pathological outliers
  GW = std::min(GW, 12000);
  GH = std::min(GH, 12000);

  out.origin_x = min_x;
  out.origin_y = min_y;
  out.width = GW;
  out.height = GH;

  const size_t N = static_cast<size_t>(GW) * static_cast<size_t>(GH);
  cv::Mat final_pgm(GH, GW, CV_8UC1, cv::Scalar(205));
  cv::Mat final_det(GH, GW, CV_8UC1, cv::Scalar(0));
  std::vector<uint16_t> total_bldg(N, 0);

  // Group samples by session_id
  std::vector<std::vector<size_t>> sess_samples(max_sess + 1);
  for (size_t i = 0; i < samples.size(); ++i) {
    int sid = std::clamp<int>(samples[i].session_id, 0, max_sess);
    sess_samples[sid].push_back(i);
  }

  // Reusable per-session vote buffers
  std::vector<uint16_t> v_dyn(N), v_free(N), v_curb(N), v_stat(N), v_rgbd(N), v_lidar(N);
  std::vector<uint32_t> stamp_mark(N, 0);
  uint32_t cur_mark = 0;
  // MicrogridSample local indices are always quantized at 0.10 m in build_local_microgrid_v2
  constexpr double smp_res = 0.10;
  const int foot_r = std::max(1, static_cast<int>(std::lround(0.30 / res)));

  for (int sid = 0; sid <= max_sess; ++sid) {
    std::fill(v_dyn.begin(), v_dyn.end(), 0);
    std::fill(v_free.begin(), v_free.end(), 0);
    std::fill(v_curb.begin(), v_curb.end(), 0);
    std::fill(v_stat.begin(), v_stat.end(), 0);
    std::fill(v_rgbd.begin(), v_rgbd.end(), 0);
    std::fill(v_lidar.begin(), v_lidar.end(), 0);
    cv::Mat v_foot(GH, GW, CV_8UC1, cv::Scalar(0));

    // Robot footprint along KFs of this session
    for (size_t k = 0; k < kf_poses.size(); ++k) {
      if (k < kf_sessions.size() && kf_sessions[k] != sid) continue;
      int fx = static_cast<int>(std::floor((kf_poses[k].t.x() - min_x) / res));
      int fy = static_cast<int>(std::floor((kf_poses[k].t.y() - min_y) / res));
      if (fx >= foot_r + 1 && fx < GW - foot_r - 1 && fy >= foot_r + 1 && fy < GH - foot_r - 1) {
        cv::circle(v_foot, cv::Point(fx, fy), foot_r, cv::Scalar(1), -1);
      }
    }

    auto vote_cell = [&](std::vector<uint16_t>& arr, int ux, int uy, uint32_t mark) {
      if (ux < 0 || ux >= GW || uy < 0 || uy >= GH) return;
      size_t flat = static_cast<size_t>(uy) * GW + static_cast<size_t>(ux);
      if (stamp_mark[flat] != mark) {
        stamp_mark[flat] = mark;
        if (arr[flat] < 65000) arr[flat]++;
      }
    };

    for (size_t sidx : sess_samples[sid]) {
      const auto& smp = samples[sidx];
      if (smp.anchor_kf_id < 0 || smp.anchor_kf_id >= static_cast<int32_t>(kf_poses.size())) continue;
      const auto& kfp = kf_poses[smp.anchor_kf_id];
      double kyaw = yaw_of(kfp.R);
      double ck = std::cos(kyaw), sk = std::sin(kyaw);
      double tx = kfp.t.x() + ck * smp.rel_x - sk * smp.rel_y;
      double ty = kfp.t.y() + sk * smp.rel_x + ck * smp.rel_y;
      double syaw = kyaw + smp.rel_yaw;
      double cy = std::cos(syaw), sy = std::sin(syaw);

      int fx = static_cast<int>(std::floor((tx - min_x) / res));
      int fy = static_cast<int>(std::floor((ty - min_y) / res));
      if (fx >= foot_r + 1 && fx < GW - foot_r - 1 && fy >= foot_r + 1 && fy < GH - foot_r - 1) {
        cv::circle(v_foot, cv::Point(fx, fy), foot_r, cv::Scalar(1), -1);
      }

      // Deduplicate per-code per-sample
      uint32_t marks[6];
      for (int c = 1; c <= 5; ++c) marks[c] = ++cur_mark;
      for (const auto& cell : smp.sem_cells) {
        double lx = (static_cast<double>(cell.ix) + 0.5) * smp_res;
        double ly = (static_cast<double>(cell.iy) + 0.5) * smp_res;
        double wx = cy * lx - sy * ly + tx;
        double wy = sy * lx + cy * ly + ty;
        int ux = static_cast<int>(std::floor((wx - min_x) / res));
        int uy = static_cast<int>(std::floor((wy - min_y) / res));
        switch (cell.code) {
          case 1: vote_cell(v_dyn, ux, uy, marks[1]); break;
          case 2: vote_cell(v_free, ux, uy, marks[2]); break;
          case 3: vote_cell(v_curb, ux, uy, marks[3]); break;
          case 4: vote_cell(v_stat, ux, uy, marks[4]); break;
          case 5: vote_cell(v_rgbd, ux, uy, marks[5]); break;
          default: break;
        }
      }

      uint32_t m_lidar = ++cur_mark;
      for (const auto& lc : smp.lidar_wall_cells) {
        double lx = (static_cast<double>(lc.ix) + 0.5) * smp_res;
        double ly = (static_cast<double>(lc.iy) + 0.5) * smp_res;
        double wx = cy * lx - sy * ly + tx;
        double wy = sy * lx + cy * ly + ty;
        int ux = static_cast<int>(std::floor((wx - min_x) / res));
        int uy = static_cast<int>(std::floor((wy - min_y) / res));
        vote_cell(v_lidar, ux, uy, m_lidar);
      }

      uint32_t m_bldg = ++cur_mark;
      for (const auto& bc : smp.bldg_cells) {
        double lx = (static_cast<double>(bc.ix) + 0.5) * smp_res;
        double ly = (static_cast<double>(bc.iy) + 0.5) * smp_res;
        double wx = cy * lx - sy * ly + tx;
        double wy = sy * lx + cy * ly + ty;
        int ux = static_cast<int>(std::floor((wx - min_x) / res));
        int uy = static_cast<int>(std::floor((wy - min_y) / res));
        vote_cell(total_bldg, ux, uy, m_bldg);
      }
    }

    // Per-session classification + Cross-day bidirectional semantic voting!
    for (int iy = 0; iy < GH; ++iy) {
      uint8_t* prow = final_pgm.ptr<uint8_t>(iy);
      uint8_t* drow = final_det.ptr<uint8_t>(iy);
      const uint8_t* frow = v_foot.ptr<uint8_t>(iy);
      for (int ix = 0; ix < GW; ++ix) {
        size_t idx = static_cast<size_t>(iy) * GW + static_cast<size_t>(ix);
        uint16_t vc = v_curb[idx], vf = v_free[idx], vd = v_dyn[idx];
        uint16_t vs = v_stat[idx], vr = v_rgbd[idx], vl = v_lidar[idx];
        bool foot = (frow[ix] > 0);

        bool is_curb = (vc >= 2) && (static_cast<float>(vc) >= 0.45f * static_cast<float>(vc + vf));
        bool is_free = ((vf >= 2) && !is_curb) || foot;
        bool is_dyn_only = (vd >= 2) && !is_free;
        bool is_sem_static = (vs >= 2);
        bool is_static = !is_free && !is_dyn_only && (is_curb || is_sem_static || (vr >= 2));
        bool is_lidar_only = !is_free && !is_dyn_only && !is_static && (vl >= lidar_k);

        if (sid == 0) {
          if (is_free) {
            prow[ix] = 254;
            drow[ix] = 1;
          } else if (is_dyn_only) {
            prow[ix] = 205;
            drow[ix] = 5;
          } else if (is_static) {
            prow[ix] = 0;
            drow[ix] = is_curb ? 2 : 3;
          } else if (is_lidar_only) {
            prow[ix] = 0;
            drow[ix] = 4;
          }
        } else {
          // Cross-day bidirectional semantic voting:
          // 1. Positive update: Dyn/Unk -> Free when newer session observes SEM_FREE or footprint
          if (is_free) {
            if (prow[ix] == 205 || drow[ix] == 5 || foot) {
              prow[ix] = 254;
              drow[ix] = 1;
            }
          }
          // 2. Reverse update: Free -> Occ ONLY via newer-session explicit SEM_STATIC_OBS or SEM_CURB_OBS!
          if (prow[ix] == 254 && (is_curb || is_sem_static) && !foot) {
            prow[ix] = 0;
            drow[ix] = is_curb ? 2 : 3;
          }
          // 3. Unknown -> new observations (Obs or Dyn)
          if (prow[ix] == 205 && drow[ix] == 0) {
            if (is_dyn_only) {
              drow[ix] = 5;
            } else if (is_static) {
              prow[ix] = 0;
              drow[ix] = is_curb ? 2 : 3;
            } else if (is_lidar_only) {
              prow[ix] = 0;
              drow[ix] = 4;
            }
          }
        }
      }
    }
  }

  // Conservative 2-pass Unknown-only interior pinhole closing (>= 6/8 Free neighbors):
  // Strictly skips Occupied (0) and Protected Parked-Car SEM_DYNAMIC (d == 5),
  // and cannot expand flat or 45-deg diagonal road boundaries.
  if (apply_pinhole_closing) {
    for (int pass = 0; pass < 2; ++pass) {
      cv::Mat next_pgm = final_pgm.clone();
      cv::Mat next_det = final_det.clone();
      for (int iy = 1; iy + 1 < GH; ++iy) {
        const uint8_t* p_prev = final_pgm.ptr<uint8_t>(iy - 1);
        const uint8_t* p_curr = final_pgm.ptr<uint8_t>(iy);
        const uint8_t* p_next = final_pgm.ptr<uint8_t>(iy + 1);
        const uint8_t* d_curr = final_det.ptr<uint8_t>(iy);
        uint8_t* out_p = next_pgm.ptr<uint8_t>(iy);
        uint8_t* out_d = next_det.ptr<uint8_t>(iy);
        for (int ix = 1; ix + 1 < GW; ++ix) {
          if (p_curr[ix] != 205 || d_curr[ix] != 0) continue;
          int fn = (p_prev[ix - 1] == 254) + (p_prev[ix] == 254) + (p_prev[ix + 1] == 254) +
                   (p_curr[ix - 1] == 254) +                       (p_curr[ix + 1] == 254) +
                   (p_next[ix - 1] == 254) + (p_next[ix] == 254) + (p_next[ix + 1] == 254);
          if (fn >= 6) {
            out_p[ix] = 254;
            out_d[ix] = 1;
          }
        }
      }
      final_pgm = std::move(next_pgm);
      final_det = std::move(next_det);
    }
  }

  // Render overview_map BGR (exact palette from phase0_semantic_25d_v2.py!)
  cv::Mat ov_bottomup(GH, GW, CV_8UC3, cv::Scalar(42, 46, 52));
  size_t cnt_free = 0, cnt_occ = 0, cnt_dyn = 0;
  for (int iy = 0; iy < GH; ++iy) {
    const uint8_t* prow = final_pgm.ptr<uint8_t>(iy);
    const uint8_t* drow = final_det.ptr<uint8_t>(iy);
    cv::Vec3b* orow = ov_bottomup.ptr<cv::Vec3b>(iy);
    for (int ix = 0; ix < GW; ++ix) {
      size_t idx = static_cast<size_t>(iy) * GW + static_cast<size_t>(ix);
      uint8_t p = prow[ix];
      uint8_t d = drow[ix];
      uint16_t b = total_bldg[idx];
      if (p == 254) cnt_free++;
      else if (p == 0) cnt_occ++;
      if (d == 5) cnt_dyn++;

      cv::Vec3b col(42, 46, 52);
      if (b >= 2) col = cv::Vec3b(145, 115, 55);
      if (d == 5) col = cv::Vec3b(135, 105, 85);
      if (d == 1) col = cv::Vec3b(232, 245, 232);
      if (d == 4) col = cv::Vec3b(90, 145, 185);
      if (d == 3) col = cv::Vec3b(45, 55, 130);
      if (d == 2) col = cv::Vec3b(35, 110, 235);
      if (b >= 5 && d != 1) col = cv::Vec3b(210, 175, 60);
      orow[ix] = col;
    }
  }

  out.free_m2 = cnt_free * res * res;
  out.occ_m2 = cnt_occ * res * res;
  out.dyn_only_m2 = cnt_dyn * res * res;
  out.nav_pgm_bottomup = final_pgm;
  cv::flip(final_pgm, out.nav_pgm_topdown, 0);
  cv::flip(ov_bottomup, out.overview_bgr_topdown, 0);
  return out;
}

// ==================== Incremental Multi-Session DualMap Cache (O(1) Live Preview) ====================
// Caches fused prior sessions (0 .. current_session_id - 1) and incrementally accumulates
// votes for the active session. Rebuilds prior base ONLY when an online loop modifies prior
// KF poses (prior_pose_ver changes) or the robot expands outside the padded grid bbox.
// Classification & cross-session merge rules are 100% bit-exact with fuse_global_dual_map().
class IncrementalDualMapCache {
 public:
  explicit IncrementalDualMapCache(
      double res = 0.20, double margin_m = 22.0, double pad_m = 24.0, int lidar_k = 3)
      : res_(res), margin_m_(margin_m), pad_m_(pad_m), lidar_k_(lidar_k) {}

  void reset() {
    initialized_ = false;
    gw_ = gh_ = 0;
    cached_cur_sid_ = -1;
    cached_prior_pose_ver_ = std::numeric_limits<uint64_t>::max();
    cached_cur_pose_ver_ = std::numeric_limits<uint64_t>::max();
    cur_kfs_ingested_ = 0;
    cur_smps_ingested_ = 0;
    cur_mark_ = 0;
  }

  bool is_initialized() const { return initialized_; }
  size_t ingested_kf_count() const { return cur_kfs_ingested_; }
  size_t ingested_sample_count() const { return cur_smps_ingested_; }

  // Check if all KF poses fit within the current grid with at least margin_m_ clearance.
  bool fits_bounds(const std::vector<Pose6D>& kf_poses) const {
    if (!initialized_ || kf_poses.empty()) return false;
    const double max_x_allowed = origin_x_ + static_cast<double>(gw_) * res_ - margin_m_;
    const double max_y_allowed = origin_y_ + static_cast<double>(gh_) * res_ - margin_m_;
    const double min_x_allowed = origin_x_ + margin_m_;
    const double min_y_allowed = origin_y_ + margin_m_;
    for (const auto& p : kf_poses) {
      if (p.t.x() < min_x_allowed || p.t.x() > max_x_allowed ||
          p.t.y() < min_y_allowed || p.t.y() > max_y_allowed) {
        return false;
      }
    }
    return true;
  }

  bool needs_prior_rebuild(
      int current_session_id,
      uint64_t prior_pose_ver,
      const std::vector<Pose6D>& kf_poses) const {
    if (!initialized_) return true;
    if (current_session_id != cached_cur_sid_) return true;
    if (prior_pose_ver != cached_prior_pose_ver_) return true;
    if (!fits_bounds(kf_poses)) return true;
    return false;
  }

  bool needs_current_rebuild(
      int current_session_id,
      uint64_t prior_pose_ver,
      uint64_t cur_pose_ver,
      const std::vector<Pose6D>& kf_poses,
      size_t total_kfs,
      size_t total_smps) const {
    if (needs_prior_rebuild(current_session_id, prior_pose_ver, kf_poses)) return true;
    if (cur_pose_ver != cached_cur_pose_ver_) return true;
    if (total_kfs < cur_kfs_ingested_ || total_smps < cur_smps_ingested_) return true;
    return false;
  }

  // Full rebuild of prior base (0 .. current_session_id - 1) and active session accumulators.
  void rebuild_all(
      const std::vector<Pose6D>& kf_poses,
      const std::vector<int>& kf_sessions,
      const std::vector<MicrogridSample>& samples,
      int current_session_id,
      uint64_t prior_pose_ver,
      uint64_t cur_pose_ver) {
    if (kf_poses.empty()) {
      reset();
      return;
    }

    double min_x = 1e9, max_x = -1e9, min_y = 1e9, max_y = -1e9;
    for (const auto& p : kf_poses) {
      min_x = std::min(min_x, p.t.x());
      max_x = std::max(max_x, p.t.x());
      min_y = std::min(min_y, p.t.y());
      max_y = std::max(max_y, p.t.y());
    }
    // Pad extra pad_m_ beyond margin_m_ so normal motion rarely triggers bbox expansion
    min_x = std::floor(min_x - margin_m_ - pad_m_);
    max_x = std::ceil(max_x + margin_m_ + pad_m_);
    min_y = std::floor(min_y - margin_m_ - pad_m_);
    max_y = std::ceil(max_y + margin_m_ + pad_m_);

    int GW = std::clamp(static_cast<int>(std::lround((max_x - min_x) / res_)), 10, 12000);
    int GH = std::clamp(static_cast<int>(std::lround((max_y - min_y) / res_)), 10, 12000);

    origin_x_ = min_x;
    origin_y_ = min_y;
    gw_ = GW;
    gh_ = GH;
    const size_t N = static_cast<size_t>(GW) * static_cast<size_t>(GH);

    prior_pgm_ = cv::Mat(GH, GW, CV_8UC1, cv::Scalar(205));
    prior_det_ = cv::Mat(GH, GW, CV_8UC1, cv::Scalar(0));
    prior_bldg_.assign(N, 0);

    cur_v_dyn_.assign(N, 0);
    cur_v_free_.assign(N, 0);
    cur_v_curb_.assign(N, 0);
    cur_v_stat_.assign(N, 0);
    cur_v_rgbd_.assign(N, 0);
    cur_v_lidar_.assign(N, 0);
    cur_bldg_.assign(N, 0);
    cur_v_foot_ = cv::Mat(GH, GW, CV_8UC1, cv::Scalar(0));
    stamp_mark_.assign(N, 0);
    cur_mark_ = 0;

    // Group samples by session_id
    const int num_sess = std::max(current_session_id + 1, 1);
    std::vector<std::vector<size_t>> sess_samples(num_sess);
    for (size_t i = 0; i < samples.size(); ++i) {
      int sid = std::clamp<int>(samples[i].session_id, 0, num_sess - 1);
      sess_samples[sid].push_back(i);
    }

    // Fuse prior sessions 0 .. current_session_id - 1 into prior_pgm_ / prior_det_ / prior_bldg_
    for (int sid = 0; sid < current_session_id; ++sid) {
      clear_cur_buffers();
      vote_session_kfs(kf_poses, kf_sessions, sid, 0, kf_poses.size());
      for (size_t sidx : sess_samples[sid]) {
        vote_single_sample(kf_poses, samples[sidx], prior_bldg_);
      }
      merge_cur_into(prior_pgm_, prior_det_, sid == 0);
    }

    // Populate active session (current_session_id) incremental buffers
    clear_cur_buffers();
    vote_session_kfs(kf_poses, kf_sessions, current_session_id, 0, kf_poses.size());
    for (size_t sidx : sess_samples[current_session_id]) {
      vote_single_sample(kf_poses, samples[sidx], cur_bldg_);
    }

    cached_cur_sid_ = current_session_id;
    cached_prior_pose_ver_ = prior_pose_ver;
    cached_cur_pose_ver_ = cur_pose_ver;
    cur_kfs_ingested_ = kf_poses.size();
    cur_smps_ingested_ = samples.size();
    initialized_ = true;
    prior_rebuilds_++;
    cur_rebuilds_++;
  }

  // Rebuild ONLY active session buffers (when intra-session loop updated current poses but prior poses didn't move).
  void rebuild_current_session(
      const std::vector<Pose6D>& kf_poses,
      const std::vector<int>& kf_sessions,
      const std::vector<MicrogridSample>& samples,
      int current_session_id,
      uint64_t cur_pose_ver) {
    clear_cur_buffers();
    vote_session_kfs(kf_poses, kf_sessions, current_session_id, 0, kf_poses.size());
    for (const auto& s : samples) {
      if (s.session_id == current_session_id) {
        vote_single_sample(kf_poses, s, cur_bldg_);
      }
    }
    cached_cur_pose_ver_ = cur_pose_ver;
    cur_kfs_ingested_ = kf_poses.size();
    cur_smps_ingested_ = samples.size();
    cur_rebuilds_++;
  }

  // O(delta) incremental ingestion of ONLY new KFs and new MicrogridSamples from active session!
  void ingest_delta(
      const std::vector<Pose6D>& kf_poses,
      const std::vector<int>& kf_sessions,
      const std::vector<MicrogridSample>& new_samples,
      size_t total_smps_after,
      int current_session_id) {
    if (!initialized_) return;
    if (kf_poses.size() > cur_kfs_ingested_) {
      vote_session_kfs(kf_poses, kf_sessions, current_session_id, cur_kfs_ingested_, kf_poses.size());
      cur_kfs_ingested_ = kf_poses.size();
    }
    for (const auto& s : new_samples) {
      if (s.session_id == current_session_id) {
        vote_single_sample(kf_poses, s, cur_bldg_);
      }
    }
    cur_smps_ingested_ = total_smps_after;
  }

  // Render DualMapResult in parallel (TBB row-parallel merge + BGR render, ~4-6 ms at 0.20 m).
  DualMapResult render_preview() const {
    DualMapResult out;
    out.resolution = res_;
    if (!initialized_ || gw_ <= 0 || gh_ <= 0) {
      out.origin_x = -10.0;
      out.origin_y = -10.0;
      out.width = 200;
      out.height = 200;
      out.nav_pgm_bottomup = cv::Mat(200, 200, CV_8UC1, cv::Scalar(205));
      out.nav_pgm_topdown = out.nav_pgm_bottomup.clone();
      out.overview_bgr_topdown = cv::Mat(200, 200, CV_8UC3, cv::Scalar(42, 46, 52));
      return out;
    }

    out.origin_x = origin_x_;
    out.origin_y = origin_y_;
    out.width = gw_;
    out.height = gh_;

    cv::Mat final_pgm(gh_, gw_, CV_8UC1);
    cv::Mat ov_bottomup(gh_, gw_, CV_8UC3);
    const bool is_first_session = (cached_cur_sid_ == 0);

    std::vector<size_t> row_free(gh_, 0), row_occ(gh_, 0), row_dyn(gh_, 0);

    tbb::parallel_for(tbb::blocked_range<int>(0, gh_), [&](const tbb::blocked_range<int>& r) {
      for (int iy = r.begin(); iy < r.end(); ++iy) {
        const uint8_t* p_base = prior_pgm_.ptr<uint8_t>(iy);
        const uint8_t* d_base = prior_det_.ptr<uint8_t>(iy);
        const uint8_t* frow = cur_v_foot_.ptr<uint8_t>(iy);
        uint8_t* prow = final_pgm.ptr<uint8_t>(iy);
        cv::Vec3b* orow = ov_bottomup.ptr<cv::Vec3b>(iy);
        size_t rf = 0, ro = 0, rd = 0;

        for (int ix = 0; ix < gw_; ++ix) {
          size_t idx = static_cast<size_t>(iy) * gw_ + static_cast<size_t>(ix);
          uint8_t p = p_base[ix];
          uint8_t d = d_base[ix];

          uint16_t vc = cur_v_curb_[idx], vf = cur_v_free_[idx], vd = cur_v_dyn_[idx];
          uint16_t vs = cur_v_stat_[idx], vr = cur_v_rgbd_[idx], vl = cur_v_lidar_[idx];
          bool foot = (frow[ix] > 0);

          apply_cell_rule(p, d, vc, vf, vd, vs, vr, vl, foot, lidar_k_, is_first_session);
          prow[ix] = p;

          uint32_t bsum = static_cast<uint32_t>(prior_bldg_[idx]) + static_cast<uint32_t>(cur_bldg_[idx]);
          uint16_t b = static_cast<uint16_t>(std::min<uint32_t>(bsum, 65000U));
          if (p == 254) rf++;
          else if (p == 0) ro++;
          if (d == 5) rd++;

          cv::Vec3b col(42, 46, 52);
          if (b >= 2) col = cv::Vec3b(145, 115, 55);
          if (d == 5) col = cv::Vec3b(135, 105, 85);
          if (d == 1) col = cv::Vec3b(232, 245, 232);
          if (d == 4) col = cv::Vec3b(90, 145, 185);
          if (d == 3) col = cv::Vec3b(45, 55, 130);
          if (d == 2) col = cv::Vec3b(35, 110, 235);
          if (b >= 5 && d != 1) col = cv::Vec3b(210, 175, 60);
          orow[ix] = col;
        }
        row_free[iy] = rf;
        row_occ[iy] = ro;
        row_dyn[iy] = rd;
      }
    });

    size_t cnt_free = 0, cnt_occ = 0, cnt_dyn = 0;
    for (int iy = 0; iy < gh_; ++iy) {
      cnt_free += row_free[iy];
      cnt_occ += row_occ[iy];
      cnt_dyn += row_dyn[iy];
    }
    out.free_m2 = cnt_free * res_ * res_;
    out.occ_m2 = cnt_occ * res_ * res_;
    out.dyn_only_m2 = cnt_dyn * res_ * res_;
    out.nav_pgm_bottomup = std::move(final_pgm);
    cv::flip(out.nav_pgm_bottomup, out.nav_pgm_topdown, 0);
    cv::flip(ov_bottomup, out.overview_bgr_topdown, 0);
    return out;
  }

  uint64_t prior_rebuild_count() const { return prior_rebuilds_; }
  uint64_t cur_rebuild_count() const { return cur_rebuilds_; }

 private:
  static inline void apply_cell_rule(
      uint8_t& p, uint8_t& d,
      uint16_t vc, uint16_t vf, uint16_t vd, uint16_t vs, uint16_t vr, uint16_t vl,
      bool foot, int lidar_k, bool is_first_session) {
    bool is_curb = (vc >= 2) && (static_cast<float>(vc) >= 0.45f * static_cast<float>(vc + vf));
    bool is_free = ((vf >= 2) && !is_curb) || foot;
    bool is_dyn_only = (vd >= 2) && !is_free;
    bool is_sem_static = (vs >= 2);
    bool is_static = !is_free && !is_dyn_only && (is_curb || is_sem_static || (vr >= 2));
    bool is_lidar_only = !is_free && !is_dyn_only && !is_static && (vl >= lidar_k);

    if (is_first_session) {
      if (is_free) {
        p = 254; d = 1;
      } else if (is_dyn_only) {
        p = 205; d = 5;
      } else if (is_static) {
        p = 0; d = is_curb ? 2 : 3;
      } else if (is_lidar_only) {
        p = 0; d = 4;
      }
    } else {
      if (is_free) {
        if (p == 205 || d == 5 || foot) {
          p = 254; d = 1;
        }
      }
      if (p == 254 && (is_curb || is_sem_static) && !foot) {
        p = 0; d = is_curb ? 2 : 3;
      }
      if (p == 205 && d == 0) {
        if (is_dyn_only) {
          d = 5;
        } else if (is_static) {
          p = 0; d = is_curb ? 2 : 3;
        } else if (is_lidar_only) {
          p = 0; d = 4;
        }
      }
    }
  }

  void clear_cur_buffers() {
    std::fill(cur_v_dyn_.begin(), cur_v_dyn_.end(), 0);
    std::fill(cur_v_free_.begin(), cur_v_free_.end(), 0);
    std::fill(cur_v_curb_.begin(), cur_v_curb_.end(), 0);
    std::fill(cur_v_stat_.begin(), cur_v_stat_.end(), 0);
    std::fill(cur_v_rgbd_.begin(), cur_v_rgbd_.end(), 0);
    std::fill(cur_v_lidar_.begin(), cur_v_lidar_.end(), 0);
    std::fill(cur_bldg_.begin(), cur_bldg_.end(), 0);
    cur_v_foot_.setTo(cv::Scalar(0));
  }

  void ensure_mark_headroom() {
    if (cur_mark_ > 0xF0000000U) {
      std::fill(stamp_mark_.begin(), stamp_mark_.end(), 0);
      cur_mark_ = 0;
    }
  }

  inline void vote_cell(std::vector<uint16_t>& arr, int ux, int uy, uint32_t mark) {
    if (ux < 0 || ux >= gw_ || uy < 0 || uy >= gh_) return;
    size_t flat = static_cast<size_t>(uy) * gw_ + static_cast<size_t>(ux);
    if (stamp_mark_[flat] != mark) {
      stamp_mark_[flat] = mark;
      if (arr[flat] < 65000) arr[flat]++;
    }
  }

  void vote_session_kfs(
      const std::vector<Pose6D>& kf_poses,
      const std::vector<int>& kf_sessions,
      int sid,
      size_t start_k,
      size_t end_k) {
    const int foot_r = std::max(1, static_cast<int>(std::lround(0.30 / res_)));
    for (size_t k = start_k; k < end_k; ++k) {
      if (k < kf_sessions.size() && kf_sessions[k] != sid) continue;
      int fx = static_cast<int>(std::floor((kf_poses[k].t.x() - origin_x_) / res_));
      int fy = static_cast<int>(std::floor((kf_poses[k].t.y() - origin_y_) / res_));
      if (fx >= foot_r + 1 && fx < gw_ - foot_r - 1 && fy >= foot_r + 1 && fy < gh_ - foot_r - 1) {
        cv::circle(cur_v_foot_, cv::Point(fx, fy), foot_r, cv::Scalar(1), -1);
      }
    }
  }

  void vote_single_sample(
      const std::vector<Pose6D>& kf_poses,
      const MicrogridSample& smp,
      std::vector<uint16_t>& bldg_target) {
    if (smp.anchor_kf_id < 0 || smp.anchor_kf_id >= static_cast<int32_t>(kf_poses.size())) return;
    ensure_mark_headroom();
    constexpr double smp_res = 0.10;
    const int foot_r = std::max(1, static_cast<int>(std::lround(0.30 / res_)));

    const auto& kfp = kf_poses[smp.anchor_kf_id];
    double kyaw = yaw_of(kfp.R);
    double ck = std::cos(kyaw), sk = std::sin(kyaw);
    double tx = kfp.t.x() + ck * smp.rel_x - sk * smp.rel_y;
    double ty = kfp.t.y() + sk * smp.rel_x + ck * smp.rel_y;
    double syaw = kyaw + smp.rel_yaw;
    double cy = std::cos(syaw), sy = std::sin(syaw);

    int fx = static_cast<int>(std::floor((tx - origin_x_) / res_));
    int fy = static_cast<int>(std::floor((ty - origin_y_) / res_));
    if (fx >= foot_r + 1 && fx < gw_ - foot_r - 1 && fy >= foot_r + 1 && fy < gh_ - foot_r - 1) {
      cv::circle(cur_v_foot_, cv::Point(fx, fy), foot_r, cv::Scalar(1), -1);
    }

    uint32_t marks[6];
    for (int c = 1; c <= 5; ++c) marks[c] = ++cur_mark_;
    for (const auto& cell : smp.sem_cells) {
      double lx = (static_cast<double>(cell.ix) + 0.5) * smp_res;
      double ly = (static_cast<double>(cell.iy) + 0.5) * smp_res;
      double wx = cy * lx - sy * ly + tx;
      double wy = sy * lx + cy * ly + ty;
      int ux = static_cast<int>(std::floor((wx - origin_x_) / res_));
      int uy = static_cast<int>(std::floor((wy - origin_y_) / res_));
      switch (cell.code) {
        case 1: vote_cell(cur_v_dyn_, ux, uy, marks[1]); break;
        case 2: vote_cell(cur_v_free_, ux, uy, marks[2]); break;
        case 3: vote_cell(cur_v_curb_, ux, uy, marks[3]); break;
        case 4: vote_cell(cur_v_stat_, ux, uy, marks[4]); break;
        case 5: vote_cell(cur_v_rgbd_, ux, uy, marks[5]); break;
        default: break;
      }
    }

    uint32_t m_lidar = ++cur_mark_;
    for (const auto& lc : smp.lidar_wall_cells) {
      double lx = (static_cast<double>(lc.ix) + 0.5) * smp_res;
      double ly = (static_cast<double>(lc.iy) + 0.5) * smp_res;
      double wx = cy * lx - sy * ly + tx;
      double wy = sy * lx + cy * ly + ty;
      int ux = static_cast<int>(std::floor((wx - origin_x_) / res_));
      int uy = static_cast<int>(std::floor((wy - origin_y_) / res_));
      vote_cell(cur_v_lidar_, ux, uy, m_lidar);
    }

    uint32_t m_bldg = ++cur_mark_;
    for (const auto& bc : smp.bldg_cells) {
      double lx = (static_cast<double>(bc.ix) + 0.5) * smp_res;
      double ly = (static_cast<double>(bc.iy) + 0.5) * smp_res;
      double wx = cy * lx - sy * ly + tx;
      double wy = sy * lx + cy * ly + ty;
      int ux = static_cast<int>(std::floor((wx - origin_x_) / res_));
      int uy = static_cast<int>(std::floor((wy - origin_y_) / res_));
      vote_cell(bldg_target, ux, uy, m_bldg);
    }
  }

  void merge_cur_into(cv::Mat& pgm, cv::Mat& det, bool is_first_session) const {
    tbb::parallel_for(tbb::blocked_range<int>(0, gh_), [&](const tbb::blocked_range<int>& r) {
      for (int iy = r.begin(); iy < r.end(); ++iy) {
        uint8_t* prow = pgm.ptr<uint8_t>(iy);
        uint8_t* drow = det.ptr<uint8_t>(iy);
        const uint8_t* frow = cur_v_foot_.ptr<uint8_t>(iy);
        for (int ix = 0; ix < gw_; ++ix) {
          size_t idx = static_cast<size_t>(iy) * gw_ + static_cast<size_t>(ix);
          apply_cell_rule(
              prow[ix], drow[ix],
              cur_v_curb_[idx], cur_v_free_[idx], cur_v_dyn_[idx],
              cur_v_stat_[idx], cur_v_rgbd_[idx], cur_v_lidar_[idx],
              frow[ix] > 0, lidar_k_, is_first_session);
        }
      }
    });
  }

  double res_ = 0.20;
  double margin_m_ = 22.0;
  double pad_m_ = 24.0;
  int lidar_k_ = 3;

  bool initialized_ = false;
  double origin_x_ = 0.0;
  double origin_y_ = 0.0;
  int gw_ = 0;
  int gh_ = 0;
  int cached_cur_sid_ = -1;
  uint64_t cached_prior_pose_ver_ = std::numeric_limits<uint64_t>::max();
  uint64_t cached_cur_pose_ver_ = std::numeric_limits<uint64_t>::max();
  size_t cur_kfs_ingested_ = 0;
  size_t cur_smps_ingested_ = 0;

  cv::Mat prior_pgm_;
  cv::Mat prior_det_;
  std::vector<uint16_t> prior_bldg_;

  std::vector<uint16_t> cur_v_dyn_, cur_v_free_, cur_v_curb_, cur_v_stat_, cur_v_rgbd_, cur_v_lidar_, cur_bldg_;
  cv::Mat cur_v_foot_;
  std::vector<uint32_t> stamp_mark_;
  uint32_t cur_mark_ = 0;

  uint64_t prior_rebuilds_ = 0;
  uint64_t cur_rebuilds_ = 0;
};

inline void write_live_preview_atomic(
    const DualMapResult& dm,
    const std::string& staging_dir,
    int seq) {
  if (staging_dir.empty() || dm.overview_bgr_topdown.empty()) return;
  std::filesystem::create_directories(staging_dir);

  cv::Mat prev;
  int pw = dm.width;
  int ph = dm.height;
  double prev_res = dm.resolution;
  if (dm.resolution < 0.15 && dm.width >= 2 && dm.height >= 2) {
    // Downsample 2x (0.10 m -> 0.20 m) for fast live web streaming
    pw = std::max(1, dm.width / 2);
    ph = std::max(1, dm.height / 2);
    cv::resize(dm.overview_bgr_topdown, prev, cv::Size(pw, ph), 0, 0, cv::INTER_AREA);
    prev_res = dm.resolution * (static_cast<double>(dm.width) / static_cast<double>(pw));
  } else {
    // Already >= 0.15 m (e.g. direct 0.20 m live preview): write directly without extra 2x downsampling
    prev = dm.overview_bgr_topdown;
  }

  std::string png_tmp = staging_dir + "/live_preview.tmp.png";
  std::string png_dst = staging_dir + "/live_preview.png";
  cv::imwrite(png_tmp, prev,
              {cv::IMWRITE_PNG_COMPRESSION, 1,
               cv::IMWRITE_PNG_STRATEGY, cv::IMWRITE_PNG_STRATEGY_RLE});
  std::filesystem::rename(png_tmp, png_dst);

  nlohmann::json meta = {
      {"seq", seq},
      {"origin", {dm.origin_x, dm.origin_y, 0.0}},
      {"resolution", prev_res},
      {"width", pw},
      {"height", ph}
  };
  std::string json_tmp = staging_dir + "/live_preview.json.tmp";
  std::string json_dst = staging_dir + "/live_preview.json";
  {
    std::ofstream fj(json_tmp);
    fj << meta.dump() << "\n";
  }
  std::filesystem::rename(json_tmp, json_dst);
}

inline nav_msgs::msg::OccupancyGrid to_occupancy_grid_msg(
    const DualMapResult& dm,
    const std::string& frame_id,
    const builtin_interfaces::msg::Time& stamp) {
  nav_msgs::msg::OccupancyGrid grid;
  grid.header.stamp = stamp;
  grid.header.frame_id = frame_id;
  grid.info.map_load_time = stamp;
  grid.info.resolution = static_cast<float>(dm.resolution);
  grid.info.width = static_cast<uint32_t>(dm.width);
  grid.info.height = static_cast<uint32_t>(dm.height);
  grid.info.origin.position.x = dm.origin_x;
  grid.info.origin.position.y = dm.origin_y;
  grid.info.origin.position.z = 0.0;
  grid.info.origin.orientation.w = 1.0;

  grid.data.resize(static_cast<size_t>(dm.width) * static_cast<size_t>(dm.height), -1);
  for (int iy = 0; iy < dm.height; ++iy) {
    const uint8_t* prow = dm.nav_pgm_bottomup.ptr<uint8_t>(iy);
    for (int ix = 0; ix < dm.width; ++ix) {
      uint8_t v = prow[ix];
      int8_t cell = -1;
      if (v >= 250) cell = 0;
      else if (v <= 10) cell = 100;
      grid.data[static_cast<size_t>(iy) * dm.width + ix] = cell;
    }
  }
  return grid;
}

}  // namespace btc_slam
