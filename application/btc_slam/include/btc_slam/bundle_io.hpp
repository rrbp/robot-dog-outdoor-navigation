#pragma once

#include "btc_slam/common_types.hpp"
#include "btc_slam/semantic_grid.hpp"
#include "btc_slam/tile_cache.hpp"

#include <Eigen/Dense>
#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace btc_slam {

struct MappingKF {
  int32_t kf_id = -1;
  int32_t session_id = 0;
  int64_t ns = 0;
  Pose6D odom_pose;
  Eigen::Matrix3d R_L_B = Eigen::Matrix3d::Identity();
  double cum_odom_dist = 0.0;

  Pose6D opt_pose;  // latest ISAM2 or GNC-LM pose
  std::vector<Eigen::Vector3f> local_submap_02m;  // in gravity-leveled L_k (kept in RAM for active session; persisted on BTC KFs!)
  int32_t btc_db_id = -1;
};

struct BetweenFactorRecord {
  int32_t kf_from = -1;
  int32_t kf_to = -1;
  uint8_t kind = 0;  // 0=odom, 1=handover_anchor, 2=loop
  Eigen::Matrix3d R_rel = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t_rel = Eigen::Vector3d::Zero();
  // For odom: sigmas (6); for anchor/loop: full 6x6 information matrix
  Eigen::Matrix<double, 6, 6> info = Eigen::Matrix<double, 6, 6>::Identity();
  double ds_m = 0.0;
};

struct BtcLocalEntry {
  int32_t db_id = -1;
  int32_t kf_id = -1;
  int32_t session_id = 0;
  pcl::PointCloud<pcl::PointXYZINormal>::Ptr planes_local;
  std::vector<BinaryDescriptor> bins_local;
  std::vector<Eigen::Vector3f> submap_02m_local;  // 5m segment static 0.20m cloud in L_k!
};

inline void kf_local_to_world_tf(
    const MappingKF& kf, const Pose6D& body_w,
    Eigen::Matrix3d& R_W_L, Eigen::Vector3d& t_W_L) {
  R_W_L = body_w.R * kf.R_L_B.transpose();
  t_W_L = body_w.t;
}

inline uint64_t p03_grid_key(double x, double y, double cell_m = 5.0) {
  int32_t gx = static_cast<int32_t>(std::floor(x / cell_m));
  int32_t gy = static_cast<int32_t>(std::floor(y / cell_m));
  return (static_cast<uint64_t>(static_cast<uint32_t>(gx)) << 32) |
         static_cast<uint64_t>(static_cast<uint32_t>(gy));
}

// ==================== Pose Graph Binary IO (mapping_state/pose_graph.bin) ====================

struct PoseGraphDisk {
  int32_t session_count = 1;
  int32_t map_version = 1;
  std::vector<MappingKF> kfs;
  std::vector<BetweenFactorRecord> edges;
};

inline void save_pose_graph_bin(const std::string& path, const PoseGraphDisk& pg) {
  std::vector<uint8_t> buf;
  buf.reserve(512 * 1024);
  const char magic[8] = {'B', 'T', 'C', 'P', 'G', 'V', '0', '2'};
  buf.insert(buf.end(), magic, magic + 8);
  append_pod(buf, pg.session_count);
  append_pod(buf, pg.map_version);
  uint32_t nk = static_cast<uint32_t>(pg.kfs.size());
  uint32_t ne = static_cast<uint32_t>(pg.edges.size());
  append_pod(buf, nk);
  append_pod(buf, ne);
  for (const auto& kf : pg.kfs) {
    append_pod(buf, kf.kf_id);
    append_pod(buf, kf.session_id);
    append_pod(buf, kf.ns);
    append_pod(buf, kf.odom_pose.t);
    append_pod(buf, kf.odom_pose.R);
    append_pod(buf, kf.R_L_B);
    append_pod(buf, kf.cum_odom_dist);
    append_pod(buf, kf.opt_pose.t);
    append_pod(buf, kf.opt_pose.R);
    append_pod(buf, kf.btc_db_id);
  }
  for (const auto& e : pg.edges) {
    append_pod(buf, e.kf_from);
    append_pod(buf, e.kf_to);
    append_pod(buf, e.kind);
    append_pod(buf, e.R_rel);
    append_pod(buf, e.t_rel);
    append_pod(buf, e.info);
    append_pod(buf, e.ds_m);
  }
  std::string tmp = path + ".tmp";
  {
    std::ofstream fout(tmp, std::ios::binary);
    fout.write(reinterpret_cast<const char*>(buf.data()), static_cast<std::streamsize>(buf.size()));
  }
  std::filesystem::rename(tmp, path);
}

inline PoseGraphDisk load_pose_graph_bin(const std::string& path) {
  std::ifstream fin(path, std::ios::binary | std::ios::ate);
  if (!fin) throw std::runtime_error("Cannot open pose_graph.bin: " + path);
  size_t sz = static_cast<size_t>(fin.tellg());
  fin.seekg(0);
  std::vector<uint8_t> buf(sz);
  fin.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(sz));
  if (sz < 8 || std::memcmp(buf.data(), "BTCPGV02", 8) != 0) {
    throw std::runtime_error("Invalid pose_graph.bin magic: " + path);
  }
  size_t off = 8;
  PoseGraphDisk pg;
  uint32_t nk = 0, ne = 0;
  read_pod(buf, off, pg.session_count);
  read_pod(buf, off, pg.map_version);
  read_pod(buf, off, nk);
  read_pod(buf, off, ne);
  pg.kfs.resize(nk);
  for (uint32_t i = 0; i < nk; ++i) {
    auto& kf = pg.kfs[i];
    read_pod(buf, off, kf.kf_id);
    read_pod(buf, off, kf.session_id);
    read_pod(buf, off, kf.ns);
    kf.odom_pose.ns = kf.ns;
    kf.opt_pose.ns = kf.ns;
    read_pod(buf, off, kf.odom_pose.t);
    read_pod(buf, off, kf.odom_pose.R);
    read_pod(buf, off, kf.R_L_B);
    read_pod(buf, off, kf.cum_odom_dist);
    read_pod(buf, off, kf.opt_pose.t);
    read_pod(buf, off, kf.opt_pose.R);
    read_pod(buf, off, kf.btc_db_id);
  }
  pg.edges.resize(ne);
  for (uint32_t i = 0; i < ne; ++i) {
    auto& e = pg.edges[i];
    read_pod(buf, off, e.kf_from);
    read_pod(buf, off, e.kf_to);
    read_pod(buf, off, e.kind);
    read_pod(buf, off, e.R_rel);
    read_pod(buf, off, e.t_rel);
    read_pod(buf, off, e.info);
    read_pod(buf, off, e.ds_m);
  }
  return pg;
}

// ==================== P0-3 Grid State JSON ====================

inline void save_p03_grid_json(
    const std::string& path,
    const std::unordered_map<uint64_t, std::vector<double>>& p03_grid) {
  nlohmann::json j;
  j["cell_m"] = 5.0;
  j["min_dyaw_deg"] = 60.0;
  j["max_per_cell"] = 2;
  j["cells"] = nlohmann::json::array();
  for (const auto& kv : p03_grid) {
    int32_t gx = static_cast<int32_t>(kv.first >> 32);
    int32_t gy = static_cast<int32_t>(kv.first & 0xFFFFFFFFULL);
    j["cells"].push_back({{"gx", gx}, {"gy", gy}, {"yaws_deg", kv.second}});
  }
  std::string tmp = path + ".tmp";
  {
    std::ofstream f(tmp);
    f << std::setw(2) << j << "\n";
  }
  std::filesystem::rename(tmp, path);
}

inline std::unordered_map<uint64_t, std::vector<double>> load_p03_grid_json(const std::string& path) {
  std::unordered_map<uint64_t, std::vector<double>> out;
  if (!std::filesystem::exists(path)) return out;
  std::ifstream f(path);
  nlohmann::json j;
  f >> j;
  if (j.contains("cells") && j["cells"].is_array()) {
    for (const auto& c : j["cells"]) {
      int32_t gx = c.at("gx").get<int32_t>();
      int32_t gy = c.at("gy").get<int32_t>();
      uint64_t key = (static_cast<uint64_t>(static_cast<uint32_t>(gx)) << 32) |
                     static_cast<uint64_t>(static_cast<uint32_t>(gy));
      out[key] = c.at("yaws_deg").get<std::vector<double>>();
    }
  }
  return out;
}

// ==================== Per-Session Microgrids & BTC Locals (.zst) ====================

inline void append_xy_bytesplit(std::vector<uint8_t>& buf, const std::vector<SparseXYCell>& cells) {
  const size_t n = cells.size();
  if (n == 0) return;
  const size_t base = buf.size();
  buf.resize(base + n * 4);
  uint8_t* x_lo = buf.data() + base;
  uint8_t* x_hi = x_lo + n;
  uint8_t* y_lo = x_hi + n;
  uint8_t* y_hi = y_lo + n;
  for (size_t i = 0; i < n; ++i) {
    uint16_t ux = static_cast<uint16_t>(cells[i].ix);
    uint16_t uy = static_cast<uint16_t>(cells[i].iy);
    x_lo[i] = static_cast<uint8_t>(ux & 0xFF);
    x_hi[i] = static_cast<uint8_t>(ux >> 8);
    y_lo[i] = static_cast<uint8_t>(uy & 0xFF);
    y_hi[i] = static_cast<uint8_t>(uy >> 8);
  }
}

inline bool read_xy_bytesplit(
    const std::vector<uint8_t>& buf, size_t& off, uint32_t n, std::vector<SparseXYCell>& out) {
  out.resize(n);
  if (n == 0) return true;
  if (off + static_cast<size_t>(n) * 4 > buf.size()) return false;
  const uint8_t* x_lo = buf.data() + off;
  const uint8_t* x_hi = x_lo + n;
  const uint8_t* y_lo = x_hi + n;
  const uint8_t* y_hi = y_lo + n;
  for (uint32_t i = 0; i < n; ++i) {
    uint16_t ux = static_cast<uint16_t>(x_lo[i]) | (static_cast<uint16_t>(x_hi[i]) << 8);
    uint16_t uy = static_cast<uint16_t>(y_lo[i]) | (static_cast<uint16_t>(y_hi[i]) << 8);
    out[i].ix = static_cast<int16_t>(ux);
    out[i].iy = static_cast<int16_t>(uy);
  }
  off += static_cast<size_t>(n) * 4;
  return true;
}

// Compact columnar SoA + byte-split format ("BTCMGV03") with zstd-5 compression.
// sem_cells (<= 6m, ix/iy in [-60, 60]) uses 3 B/cell int8 SoA when in range (100% lossless).
inline void save_session_microgrids_zst(
    const std::string& path,
    const std::vector<MicrogridSample>& samples,
    int32_t session_id,
    int zstd_level = 5) {
  std::vector<uint8_t> buf;
  buf.reserve(1024 * 1024);
  const char magic[8] = {'B', 'T', 'C', 'M', 'G', 'V', '0', '3'};
  buf.insert(buf.end(), magic, magic + 8);
  uint32_t cnt = 0;
  for (const auto& s : samples) {
    if (s.session_id == session_id) cnt++;
  }
  append_pod(buf, cnt);
  for (const auto& s : samples) {
    if (s.session_id != session_id) continue;
    append_pod(buf, s.session_id);
    append_pod(buf, s.anchor_kf_id);
    append_pod(buf, s.rel_x);
    append_pod(buf, s.rel_y);
    append_pod(buf, s.rel_yaw);

    uint32_t ns = static_cast<uint32_t>(s.sem_cells.size());
    append_pod(buf, ns);
    if (ns > 0) {
      uint8_t wide = 0;
      for (const auto& c : s.sem_cells) {
        if (c.ix < -128 || c.ix > 127 || c.iy < -128 || c.iy > 127) {
          wide = 1;
          break;
        }
      }
      append_pod(buf, wide);
      const size_t base = buf.size();
      if (wide == 0) {
        buf.resize(base + static_cast<size_t>(ns) * 3);
        int8_t* x_arr = reinterpret_cast<int8_t*>(buf.data() + base);
        int8_t* y_arr = x_arr + ns;
        uint8_t* c_arr = reinterpret_cast<uint8_t*>(y_arr + ns);
        for (uint32_t i = 0; i < ns; ++i) {
          x_arr[i] = static_cast<int8_t>(s.sem_cells[i].ix);
          y_arr[i] = static_cast<int8_t>(s.sem_cells[i].iy);
          c_arr[i] = s.sem_cells[i].code;
        }
      } else {
        buf.resize(base + static_cast<size_t>(ns) * 5);
        uint8_t* x_lo = buf.data() + base;
        uint8_t* x_hi = x_lo + ns;
        uint8_t* y_lo = x_hi + ns;
        uint8_t* y_hi = y_lo + ns;
        uint8_t* c_arr = y_hi + ns;
        for (uint32_t i = 0; i < ns; ++i) {
          uint16_t ux = static_cast<uint16_t>(s.sem_cells[i].ix);
          uint16_t uy = static_cast<uint16_t>(s.sem_cells[i].iy);
          x_lo[i] = static_cast<uint8_t>(ux & 0xFF);
          x_hi[i] = static_cast<uint8_t>(ux >> 8);
          y_lo[i] = static_cast<uint8_t>(uy & 0xFF);
          y_hi[i] = static_cast<uint8_t>(uy >> 8);
          c_arr[i] = s.sem_cells[i].code;
        }
      }
    }

    uint32_t nl = static_cast<uint32_t>(s.lidar_wall_cells.size());
    append_pod(buf, nl);
    append_xy_bytesplit(buf, s.lidar_wall_cells);

    uint32_t nb = static_cast<uint32_t>(s.bldg_cells.size());
    append_pod(buf, nb);
    append_xy_bytesplit(buf, s.bldg_cells);
  }
  write_zstd_file(path, buf, zstd_level);
}

// Backwards-compatible loader supporting both legacy "BTCMGV02" and compact "BTCMGV03".
inline void load_session_microgrids_zst(
    const std::string& path,
    std::vector<MicrogridSample>& out_samples) {
  auto buf = read_zstd_file(path);
  bool is_v2 = (buf.size() >= 12 && std::memcmp(buf.data(), "BTCMGV02", 8) == 0);
  bool is_v3 = (buf.size() >= 12 && std::memcmp(buf.data(), "BTCMGV03", 8) == 0);
  if (!is_v2 && !is_v3) {
    throw std::runtime_error("Invalid microgrid zst: " + path);
  }
  size_t off = 8;
  uint32_t cnt = 0;
  read_pod(buf, off, cnt);
  out_samples.reserve(out_samples.size() + cnt);
  for (uint32_t i = 0; i < cnt; ++i) {
    MicrogridSample s;
    read_pod(buf, off, s.session_id);
    read_pod(buf, off, s.anchor_kf_id);
    read_pod(buf, off, s.rel_x);
    read_pod(buf, off, s.rel_y);
    read_pod(buf, off, s.rel_yaw);
    uint32_t ns = 0, nl = 0, nb = 0;
    if (is_v2) {
      read_pod(buf, off, ns);
      s.sem_cells.resize(ns);
      if (ns > 0) {
        std::memcpy(s.sem_cells.data(), buf.data() + off, ns * sizeof(SparseSemCell));
        off += ns * sizeof(SparseSemCell);
      }
      read_pod(buf, off, nl);
      s.lidar_wall_cells.resize(nl);
      if (nl > 0) {
        std::memcpy(s.lidar_wall_cells.data(), buf.data() + off, nl * sizeof(SparseXYCell));
        off += nl * sizeof(SparseXYCell);
      }
      read_pod(buf, off, nb);
      s.bldg_cells.resize(nb);
      if (nb > 0) {
        std::memcpy(s.bldg_cells.data(), buf.data() + off, nb * sizeof(SparseXYCell));
        off += nb * sizeof(SparseXYCell);
      }
    } else {
      read_pod(buf, off, ns);
      s.sem_cells.resize(ns);
      if (ns > 0) {
        uint8_t wide = 0;
        read_pod(buf, off, wide);
        if (wide == 0) {
          const int8_t* x_arr = reinterpret_cast<const int8_t*>(buf.data() + off);
          const int8_t* y_arr = x_arr + ns;
          const uint8_t* c_arr = reinterpret_cast<const uint8_t*>(y_arr + ns);
          for (uint32_t j = 0; j < ns; ++j) {
            s.sem_cells[j] = {static_cast<int16_t>(x_arr[j]), static_cast<int16_t>(y_arr[j]), c_arr[j]};
          }
          off += static_cast<size_t>(ns) * 3;
        } else {
          const uint8_t* x_lo = buf.data() + off;
          const uint8_t* x_hi = x_lo + ns;
          const uint8_t* y_lo = x_hi + ns;
          const uint8_t* y_hi = y_lo + ns;
          const uint8_t* c_arr = y_hi + ns;
          for (uint32_t j = 0; j < ns; ++j) {
            uint16_t ux = static_cast<uint16_t>(x_lo[j]) | (static_cast<uint16_t>(x_hi[j]) << 8);
            uint16_t uy = static_cast<uint16_t>(y_lo[j]) | (static_cast<uint16_t>(y_hi[j]) << 8);
            s.sem_cells[j] = {static_cast<int16_t>(ux), static_cast<int16_t>(uy), c_arr[j]};
          }
          off += static_cast<size_t>(ns) * 5;
        }
      }
      read_pod(buf, off, nl);
      read_xy_bytesplit(buf, off, nl, s.lidar_wall_cells);
      read_pod(buf, off, nb);
      read_xy_bytesplit(buf, off, nb, s.bldg_cells);
    }
    out_samples.push_back(std::move(s));
  }
}

// Deduplicate overlapping 0.20m submap_02m_local voxels across adjacent BTC KFs within the same session!
// Each unique 0.20m world voxel is anchored to its nearest BTC KF in 2D (zero loss of unique voxels,
// eliminates 70-85% redundant storage across overlapping 5m BTC KFs).
inline std::pair<size_t, size_t> deduplicate_session_btc_submaps(
    std::vector<BtcLocalEntry>& entries,
    const std::vector<MappingKF>& kfs,
    const std::vector<Pose6D>& final_poses,
    int32_t session_id,
    float voxel_size = 0.20f) {
  std::vector<size_t> sess_idxs;
  for (size_t i = 0; i < entries.size(); ++i) {
    if (entries[i].session_id == session_id && !entries[i].submap_02m_local.empty()) {
      sess_idxs.push_back(i);
    }
  }
  if (sess_idxs.size() <= 1) {
    size_t pts = sess_idxs.empty() ? 0 : entries[sess_idxs[0]].submap_02m_local.size();
    return {pts, pts};
  }

  struct TfCache {
    Eigen::Matrix3d R_W_L;
    Eigen::Vector3d t_W_L;
  };
  std::vector<TfCache> tfs(sess_idxs.size());
  size_t before_pts = 0;
  for (size_t si = 0; si < sess_idxs.size(); ++si) {
    const auto& be = entries[sess_idxs[si]];
    before_pts += be.submap_02m_local.size();
    kf_local_to_world_tf(kfs[be.kf_id], final_poses[be.kf_id], tfs[si].R_W_L, tfs[si].t_W_L);
  }

  struct Owner {
    uint32_t owner_si;
    float best_d2;
  };
  std::unordered_map<VoxelKey3, Owner, VoxelKey3Hash> owners;
  owners.reserve(before_pts / 3 + 1024);
  const float inv_vs = 1.0f / voxel_size;

  // Pass 1: assign each 0.20m world voxel to its nearest BTC KF anchor in 2D
  for (size_t si = 0; si < sess_idxs.size(); ++si) {
    const auto& be = entries[sess_idxs[si]];
    const auto& R = tfs[si].R_W_L;
    const auto& t = tfs[si].t_W_L;
    for (const auto& p : be.submap_02m_local) {
      Eigen::Vector3d pw = R * p.cast<double>() + t;
      VoxelKey3 vk{
          static_cast<int32_t>(std::floor(static_cast<float>(pw.x()) * inv_vs)),
          static_cast<int32_t>(std::floor(static_cast<float>(pw.y()) * inv_vs)),
          static_cast<int32_t>(std::floor(static_cast<float>(pw.z()) * inv_vs))};
      float d2 = p.x() * p.x() + p.y() * p.y();
      auto it = owners.find(vk);
      if (it == owners.end()) {
        owners.emplace(vk, Owner{static_cast<uint32_t>(si), d2});
      } else if (d2 < it->second.best_d2) {
        it->second.owner_si = static_cast<uint32_t>(si);
        it->second.best_d2 = d2;
      }
    }
  }

  // Pass 2: retain only owned voxels per BTC KF (and prevent duplicate points in same voxel)
  size_t after_pts = 0;
  for (size_t si = 0; si < sess_idxs.size(); ++si) {
    auto& be = entries[sess_idxs[si]];
    const auto& R = tfs[si].R_W_L;
    const auto& t = tfs[si].t_W_L;
    std::vector<Eigen::Vector3f> kept;
    kept.reserve(be.submap_02m_local.size() / 2 + 64);
    for (const auto& p : be.submap_02m_local) {
      Eigen::Vector3d pw = R * p.cast<double>() + t;
      VoxelKey3 vk{
          static_cast<int32_t>(std::floor(static_cast<float>(pw.x()) * inv_vs)),
          static_cast<int32_t>(std::floor(static_cast<float>(pw.y()) * inv_vs)),
          static_cast<int32_t>(std::floor(static_cast<float>(pw.z()) * inv_vs))};
      auto it = owners.find(vk);
      if (it != owners.end() && it->second.owner_si == static_cast<uint32_t>(si)) {
        kept.push_back(p);
        it->second.owner_si = std::numeric_limits<uint32_t>::max();  // claim once
      }
    }
    after_pts += kept.size();
    be.submap_02m_local = std::move(kept);
  }
  return {before_pts, after_pts};
}

// Save BTC local descriptors + compact 6 B/pt byte-split local_submaps ("BTCLOC03", zstd-5)
inline void save_session_btc_locals_zst(
    const std::string& path,
    const std::vector<BtcLocalEntry>& entries,
    int32_t session_id,
    int zstd_level = 5) {
  std::vector<uint8_t> buf;
  buf.reserve(2 * 1024 * 1024);
  const char magic[8] = {'B', 'T', 'C', 'L', 'O', 'C', '0', '3'};
  buf.insert(buf.end(), magic, magic + 8);
  uint32_t cnt = 0;
  for (const auto& e : entries) {
    if (e.session_id == session_id) cnt++;
  }
  append_pod(buf, cnt);
  for (const auto& e : entries) {
    if (e.session_id != session_id) continue;
    append_pod(buf, e.db_id);
    append_pod(buf, e.kf_id);
    append_pod(buf, e.session_id);

    uint32_t np = static_cast<uint32_t>(e.planes_local ? e.planes_local->size() : 0);
    append_pod(buf, np);
    for (uint32_t i = 0; i < np; ++i) {
      const auto& p = e.planes_local->points[i];
      float v[6] = {p.x, p.y, p.z, p.normal_x, p.normal_y, p.normal_z};
      append_pod(buf, v);
    }

    uint32_t nb = static_cast<uint32_t>(e.bins_local.size());
    append_pod(buf, nb);
    for (const auto& b : e.bins_local) {
      float xyz[3] = {static_cast<float>(b.location_.x()),
                      static_cast<float>(b.location_.y()),
                      static_cast<float>(b.location_.z())};
      append_pod(buf, xyz);
      append_pod(buf, b.summary_);
      append_pod(buf, b.occupy_mask_);
    }

    // Compact 6 B/pt byte-split local submap (uint16_t 2mm quantized XYZ, 6 streams, zero padding)
    uint32_t ns = static_cast<uint32_t>(e.submap_02m_local.size());
    append_pod(buf, ns);
    if (ns > 0) {
      float ox = 1e9f, oy = 1e9f, oz = 1e9f;
      for (const auto& p : e.submap_02m_local) {
        ox = std::min(ox, p.x());
        oy = std::min(oy, p.y());
        oz = std::min(oz, p.z());
      }
      append_pod(buf, ox);
      append_pod(buf, oy);
      append_pod(buf, oz);
      const size_t base = buf.size();
      buf.resize(base + static_cast<size_t>(ns) * 6);
      uint8_t* x_lo = buf.data() + base;
      uint8_t* x_hi = x_lo + ns;
      uint8_t* y_lo = x_hi + ns;
      uint8_t* y_hi = y_lo + ns;
      uint8_t* z_lo = y_hi + ns;
      uint8_t* z_hi = z_lo + ns;
      for (uint32_t j = 0; j < ns; ++j) {
        const auto& p = e.submap_02m_local[j];
        uint16_t qx = static_cast<uint16_t>(std::clamp<long>(std::lround((p.x() - ox) * 500.0), 0, 65535));
        uint16_t qy = static_cast<uint16_t>(std::clamp<long>(std::lround((p.y() - oy) * 500.0), 0, 65535));
        uint16_t qz = static_cast<uint16_t>(std::clamp<long>(std::lround((p.z() - oz) * 500.0), 0, 65535));
        x_lo[j] = static_cast<uint8_t>(qx & 0xFF);
        x_hi[j] = static_cast<uint8_t>(qx >> 8);
        y_lo[j] = static_cast<uint8_t>(qy & 0xFF);
        y_hi[j] = static_cast<uint8_t>(qy >> 8);
        z_lo[j] = static_cast<uint8_t>(qz & 0xFF);
        z_hi[j] = static_cast<uint8_t>(qz >> 8);
      }
    }
  }
  write_zstd_file(path, buf, zstd_level);
}

// Backwards-compatible loader supporting both legacy "BTCLOC02" and compact "BTCLOC03".
inline void load_session_btc_locals_zst(
    const std::string& path,
    std::vector<BtcLocalEntry>& out_entries) {
  auto buf = read_zstd_file(path);
  bool is_v2 = (buf.size() >= 12 && std::memcmp(buf.data(), "BTCLOC02", 8) == 0);
  bool is_v3 = (buf.size() >= 12 && std::memcmp(buf.data(), "BTCLOC03", 8) == 0);
  if (!is_v2 && !is_v3) {
    throw std::runtime_error("Invalid btc_locals zst: " + path);
  }
  size_t off = 8;
  uint32_t cnt = 0;
  read_pod(buf, off, cnt);
  out_entries.reserve(out_entries.size() + cnt);
  for (uint32_t i = 0; i < cnt; ++i) {
    BtcLocalEntry e;
    read_pod(buf, off, e.db_id);
    read_pod(buf, off, e.kf_id);
    read_pod(buf, off, e.session_id);

    uint32_t np = 0;
    read_pod(buf, off, np);
    e.planes_local.reset(new pcl::PointCloud<pcl::PointXYZINormal>());
    e.planes_local->reserve(np);
    for (uint32_t j = 0; j < np; ++j) {
      float v[6];
      read_pod(buf, off, v);
      pcl::PointXYZINormal pt;
      pt.x = v[0]; pt.y = v[1]; pt.z = v[2];
      pt.normal_x = v[3]; pt.normal_y = v[4]; pt.normal_z = v[5];
      e.planes_local->push_back(pt);
    }

    uint32_t nb = 0;
    read_pod(buf, off, nb);
    e.bins_local.resize(nb);
    for (uint32_t j = 0; j < nb; ++j) {
      float xyz[3];
      read_pod(buf, off, xyz);
      read_pod(buf, off, e.bins_local[j].summary_);
      read_pod(buf, off, e.bins_local[j].occupy_mask_);
      e.bins_local[j].location_ = Eigen::Vector3d(xyz[0], xyz[1], xyz[2]);
    }

    uint32_t ns = 0;
    read_pod(buf, off, ns);
    e.submap_02m_local.reserve(ns);
    if (ns > 0) {
      float ox = 0, oy = 0, oz = 0;
      read_pod(buf, off, ox);
      read_pod(buf, off, oy);
      read_pod(buf, off, oz);
      if (is_v2) {
        for (uint32_t j = 0; j < ns; ++j) {
          uint16_t qx, qy, qz, pad;
          read_pod(buf, off, qx);
          read_pod(buf, off, qy);
          read_pod(buf, off, qz);
          read_pod(buf, off, pad);
          e.submap_02m_local.emplace_back(ox + qx * 0.002f, oy + qy * 0.002f, oz + qz * 0.002f);
        }
      } else {
        const uint8_t* x_lo = buf.data() + off;
        const uint8_t* x_hi = x_lo + ns;
        const uint8_t* y_lo = x_hi + ns;
        const uint8_t* y_hi = y_lo + ns;
        const uint8_t* z_lo = y_hi + ns;
        const uint8_t* z_hi = z_lo + ns;
        for (uint32_t j = 0; j < ns; ++j) {
          uint16_t qx = static_cast<uint16_t>(x_lo[j]) | (static_cast<uint16_t>(x_hi[j]) << 8);
          uint16_t qy = static_cast<uint16_t>(y_lo[j]) | (static_cast<uint16_t>(y_hi[j]) << 8);
          uint16_t qz = static_cast<uint16_t>(z_lo[j]) | (static_cast<uint16_t>(z_hi[j]) << 8);
          e.submap_02m_local.emplace_back(ox + qx * 0.002f, oy + qy * 0.002f, oz + qz * 0.002f);
        }
        off += static_cast<size_t>(ns) * 6;
      }
    }
    out_entries.push_back(std::move(e));
  }
}

// ==================== Annotations Auto-Transform (Continue Mode) ====================

inline void write_or_transform_annotations_yaml(
    const std::string& dst_path,
    const std::string& source_annotations_path,
    const std::string& frame_id,
    const std::string& map_version_str,
    const std::vector<Pose6D>& old_kf_poses,
    const std::vector<Pose6D>& new_kf_poses) {
  std::filesystem::create_directories(std::filesystem::path(dst_path).parent_path());

  YAML::Node doc;
  if (!source_annotations_path.empty() && std::filesystem::exists(source_annotations_path)) {
    doc = YAML::LoadFile(source_annotations_path);
    doc["frame"] = frame_id;
    doc["units"] = "m";
    doc["map_version"] = map_version_str;
    if (doc["annotations"] && doc["annotations"].IsSequence()) {
      for (std::size_t i = 0; i < doc["annotations"].size(); ++i) {
        YAML::Node item = doc["annotations"][i];
        item["map_version"] = map_version_str;
        if (!item["anchor_kf_id"] || !item["anchor_kf_id"].IsScalar()) continue;
        int akf = item["anchor_kf_id"].as<int>(-1);
        if (akf < 0 || akf >= static_cast<int>(new_kf_poses.size())) continue;
        const Pose6D& T_new = new_kf_poses[akf];
        const bool has_old = (akf < static_cast<int>(old_kf_poses.size()));

        // Transform vertices using local_vertices (preferred) or fallback T_new * T_old^{-1}
        if (item["local_vertices"] && item["local_vertices"].IsSequence()) {
          YAML::Node new_verts(YAML::NodeType::Sequence);
          for (const auto& lv : item["local_vertices"]) {
            Eigen::Vector3d pl(lv[0].as<double>(), lv[1].as<double>(), lv[2].as<double>());
            Eigen::Vector3d pw = T_new.R * pl + T_new.t;
            YAML::Node pt(YAML::NodeType::Sequence);
            pt.SetStyle(YAML::EmitterStyle::Flow);
            pt.push_back(pw.x());
            pt.push_back(pw.y());
            pt.push_back(pw.z());
            new_verts.push_back(pt);
          }
          item["vertices"] = new_verts;
        } else if (has_old && item["vertices"] && item["vertices"].IsSequence()) {
          const Pose6D& T_old = old_kf_poses[akf];
          YAML::Node new_verts(YAML::NodeType::Sequence);
          for (const auto& v : item["vertices"]) {
            Eigen::Vector3d po(v[0].as<double>(), v[1].as<double>(), v[2].as<double>());
            Eigen::Vector3d pl = T_old.R.transpose() * (po - T_old.t);
            Eigen::Vector3d pw = T_new.R * pl + T_new.t;
            YAML::Node pt(YAML::NodeType::Sequence);
            pt.SetStyle(YAML::EmitterStyle::Flow);
            pt.push_back(pw.x());
            pt.push_back(pw.y());
            pt.push_back(pw.z());
            new_verts.push_back(pt);
          }
          item["vertices"] = new_verts;
        }

        // Transform approach_pose using local_approach_pose (preferred) or fallback T_new * T_old^{-1}
        if (item["approach_pose"] && item["approach_pose"].IsMap()) {
          double kf_yaw_new = yaw_of(T_new.R);
          if (item["local_approach_pose"] && item["local_approach_pose"].IsMap()) {
            const auto& la = item["local_approach_pose"];
            Eigen::Vector3d pl(
                la["x"].as<double>(0.0),
                la["y"].as<double>(0.0),
                la["z"] ? la["z"].as<double>(0.0) : 0.0);
            double lyaw = la["yaw"].as<double>(0.0);
            Eigen::Vector3d pw = T_new.R * pl + T_new.t;
            item["approach_pose"]["x"] = pw.x();
            item["approach_pose"]["y"] = pw.y();
            item["approach_pose"]["yaw"] = wrap_pi(kf_yaw_new + lyaw);
          } else if (has_old) {
            const Pose6D& T_old = old_kf_poses[akf];
            Eigen::Vector3d po(
                item["approach_pose"]["x"].as<double>(0.0),
                item["approach_pose"]["y"].as<double>(0.0),
                T_old.t.z());
            double oyaw = item["approach_pose"]["yaw"].as<double>(0.0);
            Eigen::Vector3d pl = T_old.R.transpose() * (po - T_old.t);
            Eigen::Vector3d pw = T_new.R * pl + T_new.t;
            double lyaw = wrap_pi(oyaw - yaw_of(T_old.R));
            item["approach_pose"]["x"] = pw.x();
            item["approach_pose"]["y"] = pw.y();
            item["approach_pose"]["yaw"] = wrap_pi(kf_yaw_new + lyaw);
          }
        }
      }
    }
  } else {
    doc["frame"] = frame_id;
    doc["units"] = "m";
    doc["map_version"] = map_version_str;
    doc["annotations"] = YAML::Node(YAML::NodeType::Sequence);
  }

  std::string tmp = dst_path + ".tmp";
  {
    std::ofstream fout(tmp);
    fout << doc << "\n";
  }
  std::filesystem::rename(tmp, dst_path);
}

// ==================== Keyframes CSV Writer ====================

inline void write_keyframes_csv(const std::string& path, const std::vector<MappingKF>& kfs) {
  std::string tmp = path + ".tmp";
  {
    std::ofstream f(tmp);
    f << "kf_id,x,y,z,qx,qy,qz,qw,session_id,stamp_ns\n";
    f << std::fixed << std::setprecision(6);
    for (const auto& kf : kfs) {
      Eigen::Quaterniond q(kf.opt_pose.R);
      q.normalize();
      f << kf.kf_id << ","
        << kf.opt_pose.t.x() << "," << kf.opt_pose.t.y() << "," << kf.opt_pose.t.z() << ","
        << q.x() << "," << q.y() << "," << q.z() << "," << q.w() << ","
        << kf.session_id << "," << kf.ns << "\n";
    }
  }
  std::filesystem::rename(tmp, path);
}

// ==================== Nav Grid YAML & Map Meta YAML Writers ====================

inline void write_nav_grid_files(
    const std::string& staging_dir,
    const DualMapResult& dm) {
  std::string pgm_tmp = staging_dir + "/nav_grid.tmp.pgm";
  std::string pgm_dst = staging_dir + "/nav_grid.pgm";
  cv::imwrite(pgm_tmp, dm.nav_pgm_topdown);
  std::filesystem::rename(pgm_tmp, pgm_dst);

  std::string ov_tmp = staging_dir + "/overview_map.tmp.png";
  std::string ov_dst = staging_dir + "/overview_map.png";
  cv::imwrite(ov_tmp, dm.overview_bgr_topdown);
  std::filesystem::rename(ov_tmp, ov_dst);

  std::string yaml_tmp = staging_dir + "/nav_grid.yaml.tmp";
  std::string yaml_dst = staging_dir + "/nav_grid.yaml";
  {
    std::ofstream f(yaml_tmp);
    f << std::fixed << std::setprecision(4);
    f << "image: nav_grid.pgm\n";
    f << "mode: trinary\n";
    f << "resolution: " << dm.resolution << "\n";
    f << "origin: [" << dm.origin_x << ", " << dm.origin_y << ", 0.0]\n";
    f << "negate: 0\n";
    f << "occupied_thresh: 0.65\n";
    f << "free_thresh: 0.196\n";
  }
  std::filesystem::rename(yaml_tmp, yaml_dst);
}

inline void write_map_meta_v2(
    const std::string& staging_dir,
    const std::string& map_id,
    const std::string& display_name,
    const std::string& frame_id,
    int map_version,
    int session_count,
    double resolution,
    const Pose6D& final_map_to_odom) {
  Eigen::Quaterniond q(final_map_to_odom.R);
  q.normalize();
  std::string ver_str = "v" + std::to_string(map_version);
  std::string tmp = staging_dir + "/map_meta.yaml.tmp";
  std::string dst = staging_dir + "/map_meta.yaml";
  {
    std::ofstream f(tmp);
    f << std::fixed << std::setprecision(6);
    f << "bundle_schema: outdoor_navigation.map_bundle.v2\n";
    f << "map_id: \"" << map_id << "\"\n";
    f << "display_name: \"" << (display_name.empty() ? map_id : display_name) << "\"\n";
    f << "map_version: \"" << ver_str << "\"\n";
    f << "map_version_num: " << map_version << "\n";
    f << "session_count: " << session_count << "\n";
    f << "frame_id: " << frame_id << "\n";
    f << "frame: " << frame_id << "\n";
    f << "units: m\n";
    f << "resolution: " << resolution << "\n";
    f << "nav_grid: nav_grid.yaml\n";
    f << "overview_map: overview_map.png\n";
    f << "annotations: annotations/annotations.yaml\n";
    f << "btc_map: localization/btc_map.bin\n";
    f << "tiles_index: localization/tiles/tile_index.json\n";
    f << "extrinsics: localization/extrinsics.yaml\n";
    f << "keyframes: localization/keyframes.csv\n";
    f << "final_map_to_odom: ["
      << final_map_to_odom.t.x() << ", " << final_map_to_odom.t.y() << ", " << final_map_to_odom.t.z() << ", "
      << q.x() << ", " << q.y() << ", " << q.z() << ", " << q.w() << "]\n";
  }
  std::filesystem::rename(tmp, dst);
}

}  // namespace btc_slam
