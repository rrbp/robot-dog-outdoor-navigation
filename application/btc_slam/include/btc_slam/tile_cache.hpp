#pragma once

#include "btc_slam/common_types.hpp"

#include <Eigen/Dense>
#include <nanoflann.hpp>
#include <nlohmann/json.hpp>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <zstd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <list>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace btc_slam {

#pragma pack(push, 1)
struct PackedPoint8B {
  uint16_t lx;
  uint16_t ly;
  uint16_t lz;
  int8_t oct_u;
  int8_t oct_v;
};

struct TilePayloadHeader {
  char magic[4];      // "T8BS" (byte-split 8B/pt) or "T8PZ" (packed AoS 8B/pt)
  int32_t ix;
  int32_t iy;
  float ox;
  float oy;
  float oz_min;
  uint32_t num_pts;
  float tile_size_m;
};
#pragma pack(pop)
static_assert(sizeof(PackedPoint8B) == 8, "PackedPoint8B must be 8 bytes");
static_assert(sizeof(TilePayloadHeader) == 32, "TilePayloadHeader must be 32 bytes");

inline void encode_oct_normal(const Eigen::Vector3f& n_in, int8_t& out_u, int8_t& out_v) {
  float l1 = std::fabs(n_in.x()) + std::fabs(n_in.y()) + std::fabs(n_in.z());
  if (l1 < 1e-6f) {
    out_u = 0;
    out_v = 0;
    return;
  }
  float x = n_in.x() / l1;
  float y = n_in.y() / l1;
  float z = n_in.z() / l1;
  float u = x, v = y;
  if (z < 0.0f) {
    u = (1.0f - std::fabs(y)) * (x >= 0.0f ? 1.0f : -1.0f);
    v = (1.0f - std::fabs(x)) * (y >= 0.0f ? 1.0f : -1.0f);
  }
  out_u = static_cast<int8_t>(std::clamp<int>(static_cast<int>(std::lround(u * 127.0f)), -127, 127));
  out_v = static_cast<int8_t>(std::clamp<int>(static_cast<int>(std::lround(v * 127.0f)), -127, 127));
}

inline Eigen::Vector3f decode_oct_normal(int8_t in_u, int8_t in_v) {
  float u = static_cast<float>(in_u) / 127.0f;
  float v = static_cast<float>(in_v) / 127.0f;
  float z = 1.0f - std::fabs(u) - std::fabs(v);
  float x = u, y = v;
  if (z < 0.0f) {
    x = (1.0f - std::fabs(v)) * (u >= 0.0f ? 1.0f : -1.0f);
    y = (1.0f - std::fabs(u)) * (v >= 0.0f ? 1.0f : -1.0f);
  }
  Eigen::Vector3f n(x, y, z);
  float len = n.norm();
  return (len > 1e-6f) ? (n / len) : Eigen::Vector3f(0.0f, 0.0f, 1.0f);
}

inline int64_t tile_key(int32_t ix, int32_t iy) {
  return (static_cast<int64_t>(ix) << 32) | static_cast<uint32_t>(iy);
}

struct TileMetaInfo {
  int32_t ix = 0, iy = 0;
  float ox = 0, oy = 0, oz_min = 0, z_span = 0;
  uint32_t num_pts = 0;
  size_t raw_bytes = 0;
  size_t zstd_bytes = 0;
  std::string filename;
};

struct TileExportSummary {
  float tile_size_m = 50.0f;
  size_t tile_count = 0;
  size_t reused_tile_count = 0;
  size_t rebuilt_tile_count = 0;
  size_t total_pts = 0;
  size_t raw_bytes_total = 0;
  size_t zstd_bytes_total = 0;
  double export_ms = 0.0;
};

struct RawPointCloudAdaptor {
  const std::vector<Eigen::Vector3f>& pts;
  explicit RawPointCloudAdaptor(const std::vector<Eigen::Vector3f>& p) : pts(p) {}
  inline size_t kdtree_get_point_count() const { return pts.size(); }
  inline float kdtree_get_pt(const size_t idx, const size_t dim) const {
    return pts[idx][static_cast<Eigen::Index>(dim)];
  }
  template <class BBOX>
  bool kdtree_get_bbox(BBOX&) const { return false; }
};

using RawPointKDTree = nanoflann::KDTreeSingleIndexAdaptor<
    nanoflann::L2_Simple_Adaptor<float, RawPointCloudAdaptor>,
    RawPointCloudAdaptor, 3, uint32_t>;

// Fast zero-allocation multi-threaded 20-NN PCA normal estimation using nanoflann + TBB.
inline pcl::PointCloud<pcl::PointXYZINormal>::Ptr compute_normals_nanoflann_tbb(
    const std::vector<Eigen::Vector3f>& pts,
    int k_nn = 20) {
  pcl::PointCloud<pcl::PointXYZINormal>::Ptr norm_out(new pcl::PointCloud<pcl::PointXYZINormal>());
  const size_t N = pts.size();
  norm_out->resize(N);
  if (N == 0) return norm_out;

  const int K = std::clamp(k_nn, 6, 32);
  RawPointCloudAdaptor adaptor(pts);
  RawPointKDTree tree(3, adaptor, nanoflann::KDTreeSingleIndexAdaptorParams(16));
  tree.buildIndex();

  tbb::parallel_for(tbb::blocked_range<size_t>(0, N, 2048), [&](const tbb::blocked_range<size_t>& r) {
    uint32_t nn[32];
    float sqd[32];
    for (size_t i = r.begin(); i < r.end(); ++i) {
      const Eigen::Vector3f& p = pts[i];
      pcl::PointXYZINormal pn;
      pn.x = p.x();
      pn.y = p.y();
      pn.z = p.z();
      pn.normal_x = pn.normal_y = pn.normal_z = 0.0f;
      const float query[3] = {p.x(), p.y(), p.z()};
      const size_t found = tree.knnSearch(query, static_cast<size_t>(K), nn, sqd);
      if (found >= 6) {
        Eigen::Vector3f mu = Eigen::Vector3f::Zero();
        for (size_t j = 0; j < found; ++j) {
          mu += pts[nn[j]];
        }
        mu /= static_cast<float>(found);
        Eigen::Matrix3f cov = Eigen::Matrix3f::Zero();
        for (size_t j = 0; j < found; ++j) {
          Eigen::Vector3f d = pts[nn[j]] - mu;
          cov += d * d.transpose();
        }
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> es;
        es.computeDirect(cov);
        Eigen::Vector3f n = es.eigenvectors().col(0);
        pn.normal_x = n.x();
        pn.normal_y = n.y();
        pn.normal_z = n.z();
      }
      norm_out->points[i] = pn;
    }
  });
  return norm_out;
}

inline TileMetaInfo write_single_compact_tile(
    const pcl::PointCloud<pcl::PointXYZINormal>::Ptr& cloud,
    const std::vector<uint32_t>& idxs,
    int32_t ix,
    int32_t iy,
    const std::string& out_dir,
    float tile_size_m,
    int zstd_level) {
  const float ox = static_cast<float>(ix) * tile_size_m;
  const float oy = static_cast<float>(iy) * tile_size_m;
  float z_min = std::numeric_limits<float>::max();
  float z_max = std::numeric_limits<float>::lowest();
  for (uint32_t id : idxs) {
    float z = cloud->points[id].z;
    if (z < z_min) z_min = z;
    if (z > z_max) z_max = z;
  }
  const float z_span = z_max - z_min;
  const size_t N = idxs.size();
  const size_t raw_bytes = sizeof(TilePayloadHeader) + N * 8;
  std::vector<uint8_t> raw_buf(raw_bytes);

  TilePayloadHeader hdr;
  std::memcpy(hdr.magic, "T8BS", 4);
  hdr.ix = ix;
  hdr.iy = iy;
  hdr.ox = ox;
  hdr.oy = oy;
  hdr.oz_min = z_min;
  hdr.num_pts = static_cast<uint32_t>(N);
  hdr.tile_size_m = tile_size_m;
  std::memcpy(raw_buf.data(), &hdr, sizeof(hdr));

  // Byte-split layout (8 streams x N bytes):
  // [lx_lo(N)][lx_hi(N)][ly_lo(N)][ly_hi(N)][lz_lo(N)][lz_hi(N)][oct_u(N)][oct_v(N)]
  uint8_t* s0 = raw_buf.data() + sizeof(hdr);
  uint8_t* s1 = s0 + N;
  uint8_t* s2 = s1 + N;
  uint8_t* s3 = s2 + N;
  uint8_t* s4 = s3 + N;
  uint8_t* s5 = s4 + N;
  int8_t* s6 = reinterpret_cast<int8_t*>(s5 + N);
  int8_t* s7 = s6 + N;

  for (size_t j = 0; j < N; ++j) {
    const auto& p = cloud->points[idxs[j]];
    long qx = std::lround((static_cast<double>(p.x) - ox) * 1000.0);
    long qy = std::lround((static_cast<double>(p.y) - oy) * 1000.0);
    long qz = std::lround((static_cast<double>(p.z) - z_min) * 1000.0);
    uint16_t lx = static_cast<uint16_t>(std::clamp<long>(qx, 0, 65535));
    uint16_t ly = static_cast<uint16_t>(std::clamp<long>(qy, 0, 65535));
    uint16_t lz = static_cast<uint16_t>(std::clamp<long>(qz, 0, 65535));
    s0[j] = static_cast<uint8_t>(lx & 0xFF);
    s1[j] = static_cast<uint8_t>(lx >> 8);
    s2[j] = static_cast<uint8_t>(ly & 0xFF);
    s3[j] = static_cast<uint8_t>(ly >> 8);
    s4[j] = static_cast<uint8_t>(lz & 0xFF);
    s5[j] = static_cast<uint8_t>(lz >> 8);
    encode_oct_normal(Eigen::Vector3f(p.normal_x, p.normal_y, p.normal_z), s6[j], s7[j]);
  }

  std::string fname = "tile_" + std::to_string(ix) + "_" + std::to_string(iy) + ".tile.zst";
  size_t csz = write_zstd_file(out_dir + "/" + fname, raw_buf, zstd_level);
  return TileMetaInfo{ix, iy, ox, oy, z_min, z_span, static_cast<uint32_t>(N), raw_bytes, csz, fname};
}

inline void write_tile_index_json(
    const std::string& out_dir,
    float tile_size_m,
    int zstd_level,
    const TileExportSummary& summary,
    const std::vector<TileMetaInfo>& tiles_meta) {
  nlohmann::json j;
  j["tile_size_m"] = tile_size_m;
  j["point_bytes"] = 8;
  j["layout"] = "byte_split_T8BS";
  j["zstd_level"] = zstd_level;
  j["total_points"] = summary.total_pts;
  j["tile_count"] = summary.tile_count;
  j["raw_bytes_total"] = summary.raw_bytes_total;
  j["zstd_bytes_total"] = summary.zstd_bytes_total;
  j["tiles"] = nlohmann::json::array();
  for (const auto& t : tiles_meta) {
    j["tiles"].push_back({
        {"ix", t.ix}, {"iy", t.iy}, {"file", t.filename},
        {"ox", t.ox}, {"oy", t.oy}, {"oz_min", t.oz_min}, {"z_span_m", t.z_span},
        {"num_pts", t.num_pts}, {"raw_bytes", t.raw_bytes}, {"zstd_bytes", t.zstd_bytes}
    });
  }
  std::string idx_tmp = out_dir + "/tile_index.json.tmp";
  {
    std::ofstream fj(idx_tmp);
    fj << std::setw(2) << j << "\n";
  }
  std::filesystem::rename(idx_tmp, out_dir + "/tile_index.json");
}

// Export 50m 8 B/pt byte-split ("T8BS") zstd tiles + tile_index.json in parallel (TBB)
inline TileExportSummary export_compact_tiles(
    const pcl::PointCloud<pcl::PointXYZINormal>::Ptr& cloud,
    const std::string& out_dir,
    float tile_size_m = 50.0f,
    int zstd_level = 3) {
  auto t0 = std::chrono::steady_clock::now();
  std::filesystem::create_directories(out_dir);

  std::unordered_map<int64_t, std::vector<uint32_t>> buckets;
  if (cloud) {
    for (uint32_t i = 0; i < static_cast<uint32_t>(cloud->size()); ++i) {
      const auto& p = cloud->points[i];
      int32_t ix = static_cast<int32_t>(std::floor(p.x / tile_size_m));
      int32_t iy = static_cast<int32_t>(std::floor(p.y / tile_size_m));
      buckets[tile_key(ix, iy)].push_back(i);
    }
  }

  std::vector<std::pair<int32_t, int32_t>> coords;
  coords.reserve(buckets.size());
  for (const auto& kv : buckets) {
    int32_t ix = static_cast<int32_t>(kv.first >> 32);
    int32_t iy = static_cast<int32_t>(kv.first & 0xFFFFFFFFLL);
    coords.emplace_back(ix, iy);
  }
  std::sort(coords.begin(), coords.end());

  std::vector<TileMetaInfo> tiles_meta(coords.size());
  tbb::parallel_for(tbb::blocked_range<size_t>(0, coords.size()), [&](const tbb::blocked_range<size_t>& r) {
    for (size_t ci = r.begin(); ci < r.end(); ++ci) {
      auto [ix, iy] = coords[ci];
      const auto& idxs = buckets.at(tile_key(ix, iy));
      tiles_meta[ci] = write_single_compact_tile(cloud, idxs, ix, iy, out_dir, tile_size_m, zstd_level);
    }
  });

  TileExportSummary summary;
  summary.tile_size_m = tile_size_m;
  summary.tile_count = tiles_meta.size();
  summary.rebuilt_tile_count = tiles_meta.size();
  summary.reused_tile_count = 0;
  for (const auto& tm : tiles_meta) {
    summary.total_pts += tm.num_pts;
    summary.raw_bytes_total += tm.raw_bytes;
    summary.zstd_bytes_total += tm.zstd_bytes;
  }
  write_tile_index_json(out_dir, tile_size_m, zstd_level, summary, tiles_meta);

  summary.export_ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0).count();
  return summary;
}

// Incremental dirty-tile export for continue-mode Finalize:
// Reuses (hard-link or copy) untouched clean tiles from prior_tiles_dir and rebuilds ONLY dirty_keys!
inline TileExportSummary export_compact_tiles_incremental(
    const pcl::PointCloud<pcl::PointXYZINormal>::Ptr& dirty_cloud,
    const std::unordered_set<int64_t>& dirty_keys,
    const std::string& prior_tiles_dir,
    const std::string& out_dir,
    float tile_size_m = 50.0f,
    int zstd_level = 3) {
  auto t0 = std::chrono::steady_clock::now();
  std::filesystem::create_directories(out_dir);

  std::vector<TileMetaInfo> tiles_meta;
  size_t reused_cnt = 0;

  // 1. Carry over clean prior tiles from prior_tiles_dir/tile_index.json
  const std::string prior_idx_path = prior_tiles_dir + "/tile_index.json";
  if (!prior_tiles_dir.empty() && std::filesystem::exists(prior_idx_path)) {
    std::ifstream fi(prior_idx_path);
    nlohmann::json pj;
    fi >> pj;
    if (pj.contains("tiles") && pj["tiles"].is_array()) {
      for (const auto& t : pj["tiles"]) {
        int32_t ix = t.at("ix").get<int32_t>();
        int32_t iy = t.at("iy").get<int32_t>();
        int64_t key = tile_key(ix, iy);
        if (dirty_keys.count(key) > 0) continue;  // will be rebuilt
        std::string fname = t.at("file").get<std::string>();
        std::string src = prior_tiles_dir + "/" + fname;
        std::string dst = out_dir + "/" + fname;
        if (!std::filesystem::exists(src)) continue;
        hard_link_or_copy_file(src, dst);
        TileMetaInfo tm;
        tm.ix = ix;
        tm.iy = iy;
        tm.ox = t.at("ox").get<float>();
        tm.oy = t.at("oy").get<float>();
        tm.oz_min = t.at("oz_min").get<float>();
        tm.z_span = t.at("z_span_m").get<float>();
        tm.num_pts = t.at("num_pts").get<uint32_t>();
        tm.raw_bytes = t.at("raw_bytes").get<size_t>();
        tm.zstd_bytes = t.at("zstd_bytes").get<size_t>();
        tm.filename = fname;
        tiles_meta.push_back(std::move(tm));
        reused_cnt++;
      }
    }
  }

  // 2. Bucket ONLY points belonging to dirty_keys (halo points outside dirty_keys were used for normals only)
  std::unordered_map<int64_t, std::vector<uint32_t>> buckets;
  if (dirty_cloud) {
    for (uint32_t i = 0; i < static_cast<uint32_t>(dirty_cloud->size()); ++i) {
      const auto& p = dirty_cloud->points[i];
      int32_t ix = static_cast<int32_t>(std::floor(p.x / tile_size_m));
      int32_t iy = static_cast<int32_t>(std::floor(p.y / tile_size_m));
      int64_t key = tile_key(ix, iy);
      if (dirty_keys.count(key) == 0) continue;
      buckets[key].push_back(i);
    }
  }

  std::vector<std::pair<int32_t, int32_t>> dirty_coords;
  dirty_coords.reserve(buckets.size());
  for (const auto& kv : buckets) {
    int32_t ix = static_cast<int32_t>(kv.first >> 32);
    int32_t iy = static_cast<int32_t>(kv.first & 0xFFFFFFFFLL);
    dirty_coords.emplace_back(ix, iy);
  }
  std::sort(dirty_coords.begin(), dirty_coords.end());

  std::vector<TileMetaInfo> rebuilt_meta(dirty_coords.size());
  tbb::parallel_for(tbb::blocked_range<size_t>(0, dirty_coords.size()), [&](const tbb::blocked_range<size_t>& r) {
    for (size_t ci = r.begin(); ci < r.end(); ++ci) {
      auto [ix, iy] = dirty_coords[ci];
      const auto& idxs = buckets.at(tile_key(ix, iy));
      rebuilt_meta[ci] = write_single_compact_tile(dirty_cloud, idxs, ix, iy, out_dir, tile_size_m, zstd_level);
    }
  });

  for (auto& tm : rebuilt_meta) tiles_meta.push_back(std::move(tm));
  std::sort(tiles_meta.begin(), tiles_meta.end(), [](const TileMetaInfo& a, const TileMetaInfo& b) {
    return (a.ix != b.ix) ? (a.ix < b.ix) : (a.iy < b.iy);
  });

  TileExportSummary summary;
  summary.tile_size_m = tile_size_m;
  summary.tile_count = tiles_meta.size();
  summary.reused_tile_count = reused_cnt;
  summary.rebuilt_tile_count = dirty_coords.size();
  for (const auto& tm : tiles_meta) {
    summary.total_pts += tm.num_pts;
    summary.raw_bytes_total += tm.raw_bytes;
    summary.zstd_bytes_total += tm.zstd_bytes;
  }
  write_tile_index_json(out_dir, tile_size_m, zstd_level, summary, tiles_meta);

  summary.export_ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0).count();
  return summary;
}

// Compute 20-NN PCA normals on a tile's local KD-tree (core + halo) and write T8BS tile.zst directly.
// Much faster than a single global KD-tree: all tile KD-trees build & query in L2/L3 cache in parallel!
inline TileMetaInfo write_single_compact_tile_from_pts(
    const std::vector<Eigen::Vector3f>& all_pts,
    const std::vector<uint32_t>& core_idxs,
    const std::vector<uint32_t>& halo_idxs,
    int32_t ix,
    int32_t iy,
    const std::string& out_dir,
    float tile_size_m,
    int zstd_level,
    int k_nn = 20) {
  const size_t N = core_idxs.size();
  const size_t NH = halo_idxs.size();
  std::vector<Eigen::Vector3f> local_pts;
  local_pts.reserve(N + NH);

  const float ox = static_cast<float>(ix) * tile_size_m;
  const float oy = static_cast<float>(iy) * tile_size_m;
  float z_min = std::numeric_limits<float>::max();
  float z_max = std::numeric_limits<float>::lowest();
  for (uint32_t id : core_idxs) {
    const auto& p = all_pts[id];
    local_pts.push_back(p);
    if (p.z() < z_min) z_min = p.z();
    if (p.z() > z_max) z_max = p.z();
  }
  for (uint32_t id : halo_idxs) {
    local_pts.push_back(all_pts[id]);
  }
  const float z_span = (N > 0) ? (z_max - z_min) : 0.0f;

  const size_t raw_bytes = sizeof(TilePayloadHeader) + N * 8;
  std::vector<uint8_t> raw_buf(raw_bytes);

  TilePayloadHeader hdr;
  std::memcpy(hdr.magic, "T8BS", 4);
  hdr.ix = ix;
  hdr.iy = iy;
  hdr.ox = ox;
  hdr.oy = oy;
  hdr.oz_min = z_min;
  hdr.num_pts = static_cast<uint32_t>(N);
  hdr.tile_size_m = tile_size_m;
  std::memcpy(raw_buf.data(), &hdr, sizeof(hdr));

  uint8_t* s0 = raw_buf.data() + sizeof(hdr);
  uint8_t* s1 = s0 + N;
  uint8_t* s2 = s1 + N;
  uint8_t* s3 = s2 + N;
  uint8_t* s4 = s3 + N;
  uint8_t* s5 = s4 + N;
  int8_t* s6 = reinterpret_cast<int8_t*>(s5 + N);
  int8_t* s7 = s6 + N;

  if (N > 0) {
    const int K = std::clamp(k_nn, 6, 32);
    RawPointCloudAdaptor adaptor(local_pts);
    RawPointKDTree tree(3, adaptor, nanoflann::KDTreeSingleIndexAdaptorParams(16));
    tree.buildIndex();

    auto process_range = [&](size_t b, size_t e) {
      uint32_t nn[32];
      float sqd[32];
      for (size_t j = b; j < e; ++j) {
        const Eigen::Vector3f& p = local_pts[j];
        long qx = std::lround((static_cast<double>(p.x()) - ox) * 1000.0);
        long qy = std::lround((static_cast<double>(p.y()) - oy) * 1000.0);
        long qz = std::lround((static_cast<double>(p.z()) - z_min) * 1000.0);
        uint16_t lx = static_cast<uint16_t>(std::clamp<long>(qx, 0, 65535));
        uint16_t ly = static_cast<uint16_t>(std::clamp<long>(qy, 0, 65535));
        uint16_t lz = static_cast<uint16_t>(std::clamp<long>(qz, 0, 65535));
        s0[j] = static_cast<uint8_t>(lx & 0xFF);
        s1[j] = static_cast<uint8_t>(lx >> 8);
        s2[j] = static_cast<uint8_t>(ly & 0xFF);
        s3[j] = static_cast<uint8_t>(ly >> 8);
        s4[j] = static_cast<uint8_t>(lz & 0xFF);
        s5[j] = static_cast<uint8_t>(lz >> 8);

        Eigen::Vector3f normal(0.0f, 0.0f, 0.0f);
        const float query[3] = {p.x(), p.y(), p.z()};
        const size_t found = tree.knnSearch(query, static_cast<size_t>(K), nn, sqd);
        if (found >= 6) {
          Eigen::Vector3f mu = Eigen::Vector3f::Zero();
          for (size_t m = 0; m < found; ++m) mu += local_pts[nn[m]];
          mu /= static_cast<float>(found);
          Eigen::Matrix3f cov = Eigen::Matrix3f::Zero();
          for (size_t m = 0; m < found; ++m) {
            Eigen::Vector3f d = local_pts[nn[m]] - mu;
            cov += d * d.transpose();
          }
          Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> es;
          es.computeDirect(cov);
          normal = es.eigenvectors().col(0);
        }
        encode_oct_normal(normal, s6[j], s7[j]);
      }
    };

    if (N > 4096) {
      tbb::parallel_for(tbb::blocked_range<size_t>(0, N, 2048),
                        [&](const tbb::blocked_range<size_t>& r) { process_range(r.begin(), r.end()); });
    } else {
      process_range(0, N);
    }
  }

  std::string fname = "tile_" + std::to_string(ix) + "_" + std::to_string(iy) + ".tile.zst";
  size_t csz = write_zstd_file(out_dir + "/" + fname, raw_buf, zstd_level);
  return TileMetaInfo{ix, iy, ox, oy, z_min, z_span, static_cast<uint32_t>(N), raw_bytes, csz, fname};
}

// Fused per-tile parallel normals + compact T8BS export directly from 0.20m downsampled points.
inline TileExportSummary export_compact_tiles_from_pts(
    const std::vector<Eigen::Vector3f>& pts_02m,
    const std::string& out_dir,
    float tile_size_m = 50.0f,
    int zstd_level = 3,
    int k_nn = 20,
    float halo_m = 2.0f) {
  auto t0 = std::chrono::steady_clock::now();
  std::filesystem::create_directories(out_dir);

  std::unordered_map<int64_t, std::vector<uint32_t>> core_buckets;
  std::unordered_map<int64_t, std::vector<uint32_t>> halo_buckets;
  const float inv_ts = 1.0f / tile_size_m;
  for (uint32_t i = 0; i < static_cast<uint32_t>(pts_02m.size()); ++i) {
    const auto& p = pts_02m[i];
    const int32_t ix = static_cast<int32_t>(std::floor(p.x() * inv_ts));
    const int32_t iy = static_cast<int32_t>(std::floor(p.y() * inv_ts));
    const int64_t ckey = tile_key(ix, iy);
    core_buckets[ckey].push_back(i);

    const float lx = p.x() - static_cast<float>(ix) * tile_size_m;
    const float ly = p.y() - static_cast<float>(iy) * tile_size_m;
    const int dx0 = (lx < halo_m) ? -1 : 0;
    const int dx1 = (lx > tile_size_m - halo_m) ? 1 : 0;
    const int dy0 = (ly < halo_m) ? -1 : 0;
    const int dy1 = (ly > tile_size_m - halo_m) ? 1 : 0;
    if (dx0 || dx1 || dy0 || dy1) {
      for (int dx = dx0; dx <= dx1; ++dx) {
        for (int dy = dy0; dy <= dy1; ++dy) {
          if (dx == 0 && dy == 0) continue;
          halo_buckets[tile_key(ix + dx, iy + dy)].push_back(i);
        }
      }
    }
  }

  std::vector<std::pair<int32_t, int32_t>> coords;
  coords.reserve(core_buckets.size());
  for (const auto& kv : core_buckets) {
    coords.emplace_back(static_cast<int32_t>(kv.first >> 32),
                        static_cast<int32_t>(kv.first & 0xFFFFFFFFLL));
  }
  std::sort(coords.begin(), coords.end());

  static const std::vector<uint32_t> kEmptyHalo;
  std::vector<TileMetaInfo> tiles_meta(coords.size());
  tbb::parallel_for(tbb::blocked_range<size_t>(0, coords.size()), [&](const tbb::blocked_range<size_t>& r) {
    for (size_t ci = r.begin(); ci < r.end(); ++ci) {
      auto [ix, iy] = coords[ci];
      const int64_t k = tile_key(ix, iy);
      const auto& cidxs = core_buckets.at(k);
      auto hit = halo_buckets.find(k);
      const auto& hidxs = (hit != halo_buckets.end()) ? hit->second : kEmptyHalo;
      tiles_meta[ci] = write_single_compact_tile_from_pts(
          pts_02m, cidxs, hidxs, ix, iy, out_dir, tile_size_m, zstd_level, k_nn);
    }
  });

  TileExportSummary summary;
  summary.tile_size_m = tile_size_m;
  summary.tile_count = tiles_meta.size();
  summary.rebuilt_tile_count = tiles_meta.size();
  summary.reused_tile_count = 0;
  for (const auto& tm : tiles_meta) {
    summary.total_pts += tm.num_pts;
    summary.raw_bytes_total += tm.raw_bytes;
    summary.zstd_bytes_total += tm.zstd_bytes;
  }
  write_tile_index_json(out_dir, tile_size_m, zstd_level, summary, tiles_meta);
  summary.export_ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0).count();
  return summary;
}

// Fused incremental dirty-tile export directly from dirty-halo 0.20m downsampled points.
inline TileExportSummary export_compact_tiles_incremental_from_pts(
    const std::vector<Eigen::Vector3f>& dirty_pts_02m,
    const std::unordered_set<int64_t>& dirty_keys,
    const std::string& prior_tiles_dir,
    const std::string& out_dir,
    float tile_size_m = 50.0f,
    int zstd_level = 3,
    int k_nn = 20,
    float halo_m = 2.0f) {
  auto t0 = std::chrono::steady_clock::now();
  std::filesystem::create_directories(out_dir);

  std::vector<TileMetaInfo> tiles_meta;
  size_t reused_cnt = 0;

  const std::string prior_idx_path = prior_tiles_dir + "/tile_index.json";
  if (!prior_tiles_dir.empty() && std::filesystem::exists(prior_idx_path)) {
    std::ifstream fi(prior_idx_path);
    nlohmann::json pj;
    fi >> pj;
    if (pj.contains("tiles") && pj["tiles"].is_array()) {
      for (const auto& t : pj["tiles"]) {
        int32_t ix = t.at("ix").get<int32_t>();
        int32_t iy = t.at("iy").get<int32_t>();
        int64_t key = tile_key(ix, iy);
        if (dirty_keys.count(key) > 0) continue;
        std::string fname = t.at("file").get<std::string>();
        std::string src = prior_tiles_dir + "/" + fname;
        std::string dst = out_dir + "/" + fname;
        if (!std::filesystem::exists(src)) continue;
        hard_link_or_copy_file(src, dst);
        TileMetaInfo tm;
        tm.ix = ix;
        tm.iy = iy;
        tm.ox = t.at("ox").get<float>();
        tm.oy = t.at("oy").get<float>();
        tm.oz_min = t.at("oz_min").get<float>();
        tm.z_span = t.at("z_span_m").get<float>();
        tm.num_pts = t.at("num_pts").get<uint32_t>();
        tm.raw_bytes = t.at("raw_bytes").get<size_t>();
        tm.zstd_bytes = t.at("zstd_bytes").get<size_t>();
        tm.filename = fname;
        tiles_meta.push_back(std::move(tm));
        reused_cnt++;
      }
    }
  }

  std::unordered_map<int64_t, std::vector<uint32_t>> core_buckets;
  std::unordered_map<int64_t, std::vector<uint32_t>> halo_buckets;
  const float inv_ts = 1.0f / tile_size_m;
  for (uint32_t i = 0; i < static_cast<uint32_t>(dirty_pts_02m.size()); ++i) {
    const auto& p = dirty_pts_02m[i];
    const int32_t ix = static_cast<int32_t>(std::floor(p.x() * inv_ts));
    const int32_t iy = static_cast<int32_t>(std::floor(p.y() * inv_ts));
    const int64_t ckey = tile_key(ix, iy);
    if (dirty_keys.count(ckey) > 0) {
      core_buckets[ckey].push_back(i);
    }
    const float lx = p.x() - static_cast<float>(ix) * tile_size_m;
    const float ly = p.y() - static_cast<float>(iy) * tile_size_m;
    const int dx0 = (lx < halo_m) ? -1 : 0;
    const int dx1 = (lx > tile_size_m - halo_m) ? 1 : 0;
    const int dy0 = (ly < halo_m) ? -1 : 0;
    const int dy1 = (ly > tile_size_m - halo_m) ? 1 : 0;
    if (dx0 || dx1 || dy0 || dy1) {
      for (int dx = dx0; dx <= dx1; ++dx) {
        for (int dy = dy0; dy <= dy1; ++dy) {
          if (dx == 0 && dy == 0) continue;
          int64_t nk = tile_key(ix + dx, iy + dy);
          if (dirty_keys.count(nk) > 0) {
            halo_buckets[nk].push_back(i);
          }
        }
      }
    }
  }

  std::vector<std::pair<int32_t, int32_t>> dirty_coords;
  dirty_coords.reserve(core_buckets.size());
  for (const auto& kv : core_buckets) {
    dirty_coords.emplace_back(static_cast<int32_t>(kv.first >> 32),
                              static_cast<int32_t>(kv.first & 0xFFFFFFFFLL));
  }
  std::sort(dirty_coords.begin(), dirty_coords.end());

  static const std::vector<uint32_t> kEmptyHalo;
  std::vector<TileMetaInfo> rebuilt_meta(dirty_coords.size());
  tbb::parallel_for(tbb::blocked_range<size_t>(0, dirty_coords.size()), [&](const tbb::blocked_range<size_t>& r) {
    for (size_t ci = r.begin(); ci < r.end(); ++ci) {
      auto [ix, iy] = dirty_coords[ci];
      const int64_t k = tile_key(ix, iy);
      const auto& cidxs = core_buckets.at(k);
      auto hit = halo_buckets.find(k);
      const auto& hidxs = (hit != halo_buckets.end()) ? hit->second : kEmptyHalo;
      rebuilt_meta[ci] = write_single_compact_tile_from_pts(
          dirty_pts_02m, cidxs, hidxs, ix, iy, out_dir, tile_size_m, zstd_level, k_nn);
    }
  });

  for (auto& tm : rebuilt_meta) tiles_meta.push_back(std::move(tm));
  std::sort(tiles_meta.begin(), tiles_meta.end(), [](const TileMetaInfo& a, const TileMetaInfo& b) {
    return (a.ix != b.ix) ? (a.ix < b.ix) : (a.iy < b.iy);
  });

  TileExportSummary summary;
  summary.tile_size_m = tile_size_m;
  summary.tile_count = tiles_meta.size();
  summary.reused_tile_count = reused_cnt;
  summary.rebuilt_tile_count = dirty_coords.size();
  for (const auto& tm : tiles_meta) {
    summary.total_pts += tm.num_pts;
    summary.raw_bytes_total += tm.raw_bytes;
    summary.zstd_bytes_total += tm.zstd_bytes;
  }
  write_tile_index_json(out_dir, tile_size_m, zstd_level, summary, tiles_meta);
  summary.export_ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0).count();
  return summary;
}

// ==================== LRU-16 nanoflann Tile Cache ====================

struct TileCloudAdaptor {
  const std::vector<float>& xyz;
  explicit TileCloudAdaptor(const std::vector<float>& d) : xyz(d) {}
  inline size_t kdtree_get_point_count() const { return xyz.size() / 3; }
  inline float kdtree_get_pt(const size_t idx, const size_t dim) const {
    return xyz[3 * idx + dim];
  }
  template <class BBOX>
  bool kdtree_get_bbox(BBOX&) const { return false; }
};

using TileKDTree = nanoflann::KDTreeSingleIndexAdaptor<
    nanoflann::L2_Simple_Adaptor<float, TileCloudAdaptor>,
    TileCloudAdaptor, 3, uint32_t>;

struct CachedTile {
  int32_t ix = 0, iy = 0;
  float x_min = 0, x_max = 0, y_min = 0, y_max = 0, z_min = 0, z_max = 0;
  uint32_t num_pts = 0;
  std::vector<float> xyz;
  std::vector<float> nxyz;
  std::unique_ptr<TileCloudAdaptor> adaptor;
  std::unique_ptr<TileKDTree> tree;
};

inline std::shared_ptr<CachedTile> load_tile_file(const std::string& path) {
  auto raw_buf = read_zstd_file(path);
  if (raw_buf.size() < sizeof(TilePayloadHeader)) {
    throw std::runtime_error("Truncated tile header in " + path);
  }
  TilePayloadHeader hdr;
  std::memcpy(&hdr, raw_buf.data(), sizeof(hdr));
  bool is_bs = (std::memcmp(hdr.magic, "T8BS", 4) == 0);
  bool is_pz = (std::memcmp(hdr.magic, "T8PZ", 4) == 0);
  if (!is_bs && !is_pz) {
    throw std::runtime_error("Bad tile magic in " + path);
  }
  const size_t N = hdr.num_pts;
  if (raw_buf.size() < sizeof(TilePayloadHeader) + N * 8) {
    throw std::runtime_error("Truncated tile payload in " + path);
  }

  auto tile = std::make_shared<CachedTile>();
  tile->ix = hdr.ix;
  tile->iy = hdr.iy;
  tile->num_pts = hdr.num_pts;
  tile->xyz.resize(N * 3);
  tile->nxyz.resize(N * 3);
  tile->x_min = tile->y_min = tile->z_min = std::numeric_limits<float>::max();
  tile->x_max = tile->y_max = tile->z_max = std::numeric_limits<float>::lowest();

  if (is_bs) {
    const uint8_t* s0 = raw_buf.data() + sizeof(hdr);
    const uint8_t* s1 = s0 + N;
    const uint8_t* s2 = s1 + N;
    const uint8_t* s3 = s2 + N;
    const uint8_t* s4 = s3 + N;
    const uint8_t* s5 = s4 + N;
    const int8_t* s6 = reinterpret_cast<const int8_t*>(s5 + N);
    const int8_t* s7 = s6 + N;
    for (size_t i = 0; i < N; ++i) {
      uint16_t lx = static_cast<uint16_t>(s0[i]) | (static_cast<uint16_t>(s1[i]) << 8);
      uint16_t ly = static_cast<uint16_t>(s2[i]) | (static_cast<uint16_t>(s3[i]) << 8);
      uint16_t lz = static_cast<uint16_t>(s4[i]) | (static_cast<uint16_t>(s5[i]) << 8);
      float x = hdr.ox + lx * 0.001f;
      float y = hdr.oy + ly * 0.001f;
      float z = hdr.oz_min + lz * 0.001f;
      tile->xyz[3 * i + 0] = x;
      tile->xyz[3 * i + 1] = y;
      tile->xyz[3 * i + 2] = z;
      if (x < tile->x_min) tile->x_min = x;
      if (x > tile->x_max) tile->x_max = x;
      if (y < tile->y_min) tile->y_min = y;
      if (y > tile->y_max) tile->y_max = y;
      if (z < tile->z_min) tile->z_min = z;
      if (z > tile->z_max) tile->z_max = z;
      Eigen::Vector3f n = decode_oct_normal(s6[i], s7[i]);
      tile->nxyz[3 * i + 0] = n.x();
      tile->nxyz[3 * i + 1] = n.y();
      tile->nxyz[3 * i + 2] = n.z();
    }
  } else {
    const auto* packed = reinterpret_cast<const PackedPoint8B*>(raw_buf.data() + sizeof(hdr));
    for (size_t i = 0; i < N; ++i) {
      float x = hdr.ox + packed[i].lx * 0.001f;
      float y = hdr.oy + packed[i].ly * 0.001f;
      float z = hdr.oz_min + packed[i].lz * 0.001f;
      tile->xyz[3 * i + 0] = x;
      tile->xyz[3 * i + 1] = y;
      tile->xyz[3 * i + 2] = z;
      if (x < tile->x_min) tile->x_min = x;
      if (x > tile->x_max) tile->x_max = x;
      if (y < tile->y_min) tile->y_min = y;
      if (y > tile->y_max) tile->y_max = y;
      if (z < tile->z_min) tile->z_min = z;
      if (z > tile->z_max) tile->z_max = z;
      Eigen::Vector3f n = decode_oct_normal(packed[i].oct_u, packed[i].oct_v);
      tile->nxyz[3 * i + 0] = n.x();
      tile->nxyz[3 * i + 1] = n.y();
      tile->nxyz[3 * i + 2] = n.z();
    }
  }

  tile->adaptor = std::make_unique<TileCloudAdaptor>(tile->xyz);
  tile->tree = std::make_unique<TileKDTree>(
      3, *tile->adaptor, nanoflann::KDTreeSingleIndexAdaptorParams(16));
  tile->tree->buildIndex();
  return tile;
}

class TileLruCache {
 public:
  TileLruCache() = default;

  bool load_index(const std::string& index_json_path, size_t capacity = 16) {
    clear();
    capacity_ = capacity;
    std::ifstream fin(index_json_path);
    if (!fin) return false;
    nlohmann::json j;
    fin >> j;
    tile_size_m_ = j.value("tile_size_m", 50.0f);
    tile_dir_ = std::filesystem::path(index_json_path).parent_path().string();
    available_.clear();
    if (j.contains("tiles") && j["tiles"].is_array()) {
      for (const auto& t : j["tiles"]) {
        int32_t ix = t.at("ix").get<int32_t>();
        int32_t iy = t.at("iy").get<int32_t>();
        std::string file = t.at("file").get<std::string>();
        available_[tile_key(ix, iy)] = tile_dir_ + "/" + file;
      }
    }
    return !available_.empty();
  }

  void clear() {
    lru_list_.clear();
    map_.clear();
  }

  bool empty() const { return available_.empty(); }
  size_t total_available_tiles() const { return available_.size(); }
  size_t cached_count() const { return lru_list_.size(); }
  float tile_size_m() const { return tile_size_m_; }

  std::shared_ptr<CachedTile> get_tile(int32_t ix, int32_t iy) {
    int64_t k = tile_key(ix, iy);
    auto av = available_.find(k);
    if (av == available_.end()) return nullptr;
    auto it = map_.find(k);
    if (it != map_.end()) {
      lru_list_.splice(lru_list_.begin(), lru_list_, it->second);
      return it->second->second;
    }
    auto tile = load_tile_file(av->second);
    lru_list_.emplace_front(k, tile);
    map_[k] = lru_list_.begin();
    if (lru_list_.size() > capacity_) {
      auto last = std::prev(lru_list_.end());
      map_.erase(last->first);
      lru_list_.pop_back();
    }
    return tile;
  }

  struct Window3x3 {
    int32_t cx = 0, cy = 0;
    float tile_size_m = 50.0f;
    std::array<std::shared_ptr<CachedTile>, 9> tiles;
    int loaded_count = 0;
  };

  Window3x3 get_3x3(double x, double y) {
    Window3x3 w;
    w.cx = static_cast<int32_t>(std::floor(x / tile_size_m_));
    w.cy = static_cast<int32_t>(std::floor(y / tile_size_m_));
    w.tile_size_m = tile_size_m_;
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        auto t = get_tile(w.cx + dx, w.cy + dy);
        w.tiles[(dx + 1) * 3 + (dy + 1)] = t;
        if (t) w.loaded_count++;
      }
    }
    return w;
  }

 private:
  std::string tile_dir_;
  float tile_size_m_ = 50.0f;
  size_t capacity_ = 16;
  std::unordered_map<int64_t, std::string> available_;
  using Entry = std::pair<int64_t, std::shared_ptr<CachedTile>>;
  std::list<Entry> lru_list_;
  std::unordered_map<int64_t, std::list<Entry>::iterator> map_;
};

inline float dist2_point_box_2d(float x, float y, const CachedTile& t) {
  float dx = 0.0f;
  if (x < t.x_min) dx = t.x_min - x;
  else if (x > t.x_max) dx = x - t.x_max;
  float dy = 0.0f;
  if (y < t.y_min) dy = t.y_min - y;
  else if (y > t.y_max) dy = y - t.y_max;
  return dx * dx + dy * dy;
}

inline bool search_3x3_1nn(
    const TileLruCache::Window3x3& win,
    float qx, float qy, float qz,
    float max_sqd,
    const CachedTile*& best_tile,
    uint32_t& best_idx,
    float& best_sqd) {
  best_tile = nullptr;
  best_idx = 0;
  best_sqd = max_sqd;
  const float q[3] = {qx, qy, qz};

  int32_t tx = static_cast<int32_t>(std::floor(qx / win.tile_size_m));
  int32_t ty = static_cast<int32_t>(std::floor(qy / win.tile_size_m));
  int home_slot = -1;
  int dx_h = tx - win.cx;
  int dy_h = ty - win.cy;
  if (dx_h >= -1 && dx_h <= 1 && dy_h >= -1 && dy_h <= 1) {
    home_slot = (dx_h + 1) * 3 + (dy_h + 1);
    const auto& ht = win.tiles[home_slot];
    if (ht && ht->num_pts > 0) {
      uint32_t idx = 0;
      float sqd = 0;
      if (ht->tree->rknnSearch(q, 1, &idx, &sqd, best_sqd) > 0 && sqd <= best_sqd) {
        best_sqd = sqd;
        best_tile = ht.get();
        best_idx = idx;
      }
    }
  }

  for (int slot = 0; slot < 9; ++slot) {
    if (slot == home_slot) continue;
    const auto& t = win.tiles[slot];
    if (!t || t->num_pts == 0) continue;
    if (dist2_point_box_2d(qx, qy, *t) > best_sqd) continue;
    uint32_t idx = 0;
    float sqd = 0;
    if (t->tree->rknnSearch(q, 1, &idx, &sqd, best_sqd) > 0 && sqd <= best_sqd) {
      best_sqd = sqd;
      best_tile = t.get();
      best_idx = idx;
    }
  }
  return best_tile != nullptr;
}

// ==================== Stage-2 / Stage-B Point-to-Plane ICP ====================

struct IcpResult {
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
  double inlier_ratio_30cm = 0.0;
  double inlier_rmse_m = 99.0;
  double ms = 0.0;
  int used_corrs = 0;
  int active_tiles = 0;
  double lam_min_tt = 0.0;
  double lam_max_tt = 0.0;
  double kappa_tt = 1e9;
  Eigen::Matrix<double, 6, 6> info_L = Eigen::Matrix<double, 6, 6>::Identity();
};

// Convert left-perturbation 6x6 info in target frame L_j to right-perturbation 6x6 info in B_i (GTSAM tangent)
inline Eigen::Matrix<double, 6, 6> convert_and_regularize_info_for_gtsam(
    const Eigen::Matrix<double, 6, 6>& info_L,
    const Eigen::Matrix3d& R_Lj_Bj,
    const Eigen::Matrix3d& R_Bj_Bi,
    const Eigen::Vector3d& t_Bj_Bi) {
  Eigen::Matrix3d R_a = R_Lj_Bj * R_Bj_Bi;
  Eigen::Vector3d t_a = R_Lj_Bj * t_Bj_Bi;
  Eigen::Matrix<double, 6, 6> Ad = Eigen::Matrix<double, 6, 6>::Zero();
  Ad.block<3, 3>(0, 0) = R_a;
  Ad.block<3, 3>(3, 0) = skew3(t_a) * R_a;
  Ad.block<3, 3>(3, 3) = R_a;

  Eigen::Matrix<double, 6, 6> O = Ad.transpose() * info_L * Ad;
  O = 0.5 * (O + O.transpose());

  auto clamp_block = [](Eigen::Matrix3d B, double min_std, double max_std) -> Eigen::Matrix3d {
    B = 0.5 * (B + B.transpose());
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(B);
    Eigen::Vector3d ev = es.eigenvalues();
    double lo = 1.0 / (max_std * max_std);
    double hi = 1.0 / (min_std * min_std);
    for (int i = 0; i < 3; ++i) ev(i) = std::clamp(ev(i), lo, hi);
    Eigen::Matrix3d V = es.eigenvectors();
    return (V * ev.asDiagonal() * V.transpose()).eval();
  };
  Eigen::Matrix3d R_blk = clamp_block(O.block<3, 3>(0, 0), 0.5 * M_PI / 180.0, 4.0 * M_PI / 180.0);
  Eigen::Matrix3d T_blk = clamp_block(O.block<3, 3>(3, 3), 0.05, 0.45);
  Eigen::Matrix<double, 6, 6> reg = Eigen::Matrix<double, 6, 6>::Zero();
  reg.block<3, 3>(0, 0) = R_blk;
  reg.block<3, 3>(3, 3) = T_blk;

  Eigen::Matrix<double, 6, 6> cand = reg;
  cand.block<3, 3>(0, 3) = 0.25 * O.block<3, 3>(0, 3);
  cand.block<3, 3>(3, 0) = cand.block<3, 3>(0, 3).transpose();
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> es6(cand);
  if (es6.eigenvalues().minCoeff() > 1.0) return cand;
  return reg;
}

inline IcpResult run_icp_tiled_3x3(
    const std::vector<Eigen::Vector3d>& src_pts,
    TileLruCache& cache,
    const Eigen::Matrix3d& init_R, const Eigen::Vector3d& init_t,
    bool project_degenerate_axes = false,
    int max_iters = 15, double max_corr_dist = 0.8, int max_samples = 3000) {
  auto win = cache.get_3x3(init_t.x(), init_t.y());
  auto t0 = std::chrono::steady_clock::now();
  IcpResult res;
  res.R = init_R;
  res.t = init_t;
  res.active_tiles = win.loaded_count;
  if (win.loaded_count == 0 || src_pts.empty()) return res;

  Eigen::Matrix3d R = init_R;
  Eigen::Vector3d t = init_t;
  int step = std::max<int>(1, static_cast<int>(src_pts.size()) / max_samples);

  for (int it = 0; it < max_iters; ++it) {
    float gate2 = static_cast<float>((it < 5) ? (max_corr_dist * max_corr_dist) : (0.45 * 0.45));
    Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> g = Eigen::Matrix<double, 6, 1>::Zero();
    int used = 0;
    for (size_t i = 0; i < src_pts.size(); i += step) {
      Eigen::Vector3d pw = R * src_pts[i] + t;
      const CachedTile* bt = nullptr;
      uint32_t bidx = 0;
      float bsqd = 0;
      if (!search_3x3_1nn(win, float(pw.x()), float(pw.y()), float(pw.z()),
                          gate2, bt, bidx, bsqd)) {
        continue;
      }
      Eigen::Vector3d n(bt->nxyz[3 * bidx + 0], bt->nxyz[3 * bidx + 1], bt->nxyz[3 * bidx + 2]);
      if (n.squaredNorm() < 0.5) continue;
      Eigen::Vector3d tp(bt->xyz[3 * bidx + 0], bt->xyz[3 * bidx + 1], bt->xyz[3 * bidx + 2]);
      double r = n.dot(pw - tp);
      double w = (std::fabs(r) <= 0.15) ? 1.0 : (0.15 / std::fabs(r));
      Eigen::Matrix<double, 1, 6> J;
      Eigen::Vector3d c = pw.cross(n);
      J << c.x(), c.y(), c.z(), n.x(), n.y(), n.z();
      H += w * (J.transpose() * J);
      g += w * (J.transpose() * r);
      used++;
    }
    if (used < 30) break;
    Eigen::Matrix<double, 6, 6> H_reg = H + 1e-4 * Eigen::Matrix<double, 6, 6>::Identity();
    Eigen::Matrix<double, 6, 1> dx = -H_reg.ldlt().solve(g);
    Eigen::Vector3d dw = dx.head<3>();
    Eigen::Vector3d dt = dx.tail<3>();

    if (project_degenerate_axes) {
      // Project out weakly constrained translation eigenvectors of H_tt (lambda_i < 80 or kappa_tt > 15 along weak axis)
      Eigen::Matrix3d H_tt = H.bottomRightCorner<3, 3>();
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es3(H_tt);
      Eigen::Vector3d ev = es3.eigenvalues();
      Eigen::Matrix3d V = es3.eigenvectors();
      double lmax = std::max(ev(2), 1e-9);
      double lmin = std::max(ev(0), 0.0);
      double kappa = (lmin > 1e-9) ? (lmax / lmin) : 1e9;
      // Convert left-perturbation translation step at body origin: dt_body = dw x t + dt
      Eigen::Vector3d dt_body = dw.cross(t) + dt;
      Eigen::Vector3d dt_proj = Eigen::Vector3d::Zero();
      for (int axis = 0; axis < 3; ++axis) {
        bool weak = (ev(axis) < 80.0) || (kappa > 15.0 && (lmax / std::max(ev(axis), 1e-9)) > 15.0);
        if (!weak) {
          Eigen::Vector3d v = V.col(axis);
          dt_proj += (dt_body.dot(v)) * v;
        }
      }
      dt = dt_proj - dw.cross(t);
    }

    double ang = dw.norm();
    Eigen::Matrix3d dR = Eigen::Matrix3d::Identity();
    if (ang > 1e-9) dR = Eigen::AngleAxisd(ang, dw / ang).toRotationMatrix();
    R = dR * R;
    t = dR * t + dt;
    if (ang < 1e-4 && dt.norm() < 1e-3) break;
  }

  // Stage-B smoothness clamp: clamp total correction vs init to < 0.5 m / 5 deg when projecting
  if (project_degenerate_axes) {
    Eigen::Vector3d total_dt = t - init_t;
    double dt_n = total_dt.norm();
    if (dt_n > 0.5) {
      t = init_t + total_dt * (0.5 / dt_n);
    }
    Eigen::Matrix3d dR_tot = R * init_R.transpose();
    Eigen::AngleAxisd aa(dR_tot);
    double max_rad = 5.0 * M_PI / 180.0;
    if (aa.angle() > max_rad) {
      R = Eigen::AngleAxisd(max_rad, aa.axis()).toRotationMatrix() * init_R;
    }
  }

  // Overlap 30cm evaluation
  int cnt = 0, inl = 0;
  double sq_sum = 0.0;
  for (size_t i = 0; i < src_pts.size(); i += step) {
    Eigen::Vector3d p = R * src_pts[i] + t;
    cnt++;
    const CachedTile* bt = nullptr;
    uint32_t bidx = 0;
    float bsqd = 0;
    if (search_3x3_1nn(win, float(p.x()), float(p.y()), float(p.z()),
                       0.09f, bt, bidx, bsqd)) {
      inl++;
      sq_sum += bsqd;
    }
  }

  // Converged 6x6 Hessian H & H_tt audit
  Eigen::Matrix<double, 6, 6> H6 = Eigen::Matrix<double, 6, 6>::Zero();
  double r2_sum = 0.0;
  int used_h = 0;
  const float final_gate2 = 0.45f * 0.45f;
  for (size_t i = 0; i < src_pts.size(); i += step) {
    Eigen::Vector3d pw = R * src_pts[i] + t;
    const CachedTile* bt = nullptr;
    uint32_t bidx = 0;
    float bsqd = 0;
    if (!search_3x3_1nn(win, float(pw.x()), float(pw.y()), float(pw.z()),
                        final_gate2, bt, bidx, bsqd)) {
      continue;
    }
    Eigen::Vector3d n(bt->nxyz[3 * bidx + 0], bt->nxyz[3 * bidx + 1], bt->nxyz[3 * bidx + 2]);
    if (n.squaredNorm() < 0.5) continue;
    Eigen::Vector3d tp(bt->xyz[3 * bidx + 0], bt->xyz[3 * bidx + 1], bt->xyz[3 * bidx + 2]);
    double r = n.dot(pw - tp);
    double w = (std::fabs(r) <= 0.15) ? 1.0 : (0.15 / std::fabs(r));
    Eigen::Vector3d p_rel = pw - t;
    Eigen::Vector3d c = p_rel.cross(n);
    Eigen::Matrix<double, 1, 6> J;
    J << c.x(), c.y(), c.z(), n.x(), n.y(), n.z();
    H6 += w * (J.transpose() * J);
    r2_sum += r * r;
    used_h++;
  }

  if (used_h >= 6) {
    Eigen::Matrix3d H_tt = H6.bottomRightCorner<3, 3>();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es3(H_tt);
    Eigen::Vector3d ev3 = es3.eigenvalues();
    res.lam_min_tt = std::max(0.0, ev3(0));
    res.lam_max_tt = std::max(0.0, ev3(2));
    res.kappa_tt = (res.lam_min_tt > 1e-9) ? (res.lam_max_tt / res.lam_min_tt) : 1e9;

    double sigma2 = std::max(0.06 * 0.06, r2_sum / static_cast<double>(used_h));
    double eff_scale = 20.0 / static_cast<double>(used_h);
    res.info_L = (eff_scale / sigma2) * H6;
    res.info_L = 0.5 * (res.info_L + res.info_L.transpose());
  }

  res.R = R;
  res.t = t;
  res.inlier_ratio_30cm = cnt ? (static_cast<double>(inl) / cnt) : 0.0;
  res.inlier_rmse_m = inl ? std::sqrt(sq_sum / inl) : 99.0;
  res.used_corrs = used_h;
  res.ms = std::chrono::duration<double, std::milli>(
               std::chrono::steady_clock::now() - t0).count();
  return res;
}

inline IcpResult run_icp_local_pcl(
    const std::vector<Eigen::Vector3d>& src_pts,
    const pcl::PointCloud<pcl::PointXYZINormal>::Ptr& tgt_normals,
    const pcl::KdTreeFLANN<pcl::PointXYZ>& tgt_tree,
    const Eigen::Matrix3d& init_R, const Eigen::Vector3d& init_t,
    int max_iters = 15, double max_corr_dist = 0.8, int max_samples = 3000) {
  auto t0 = std::chrono::steady_clock::now();
  IcpResult res;
  res.R = init_R;
  res.t = init_t;
  if (!tgt_normals || tgt_normals->empty() || src_pts.empty()) return res;

  Eigen::Matrix3d R = init_R;
  Eigen::Vector3d t = init_t;
  int step = std::max<int>(1, static_cast<int>(src_pts.size()) / max_samples);
  std::vector<int> idx(1);
  std::vector<float> sqd(1);

  Eigen::Matrix<double, 6, 6> last_H = Eigen::Matrix<double, 6, 6>::Identity();
  int last_used = 0;
  double last_r2_sum = 0.0;

  for (int it = 0; it < max_iters; ++it) {
    double gate2 = (it < 5) ? (max_corr_dist * max_corr_dist) : (0.45 * 0.45);
    Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> g = Eigen::Matrix<double, 6, 1>::Zero();
    int used = 0;
    double r2_sum = 0.0;
    for (size_t i = 0; i < src_pts.size(); i += step) {
      Eigen::Vector3d pw = R * src_pts[i] + t;
      pcl::PointXYZ q(float(pw.x()), float(pw.y()), float(pw.z()));
      if (tgt_tree.nearestKSearch(q, 1, idx, sqd) <= 0 || sqd[0] > gate2) continue;
      const auto& tp = tgt_normals->points[idx[0]];
      Eigen::Vector3d n(tp.normal_x, tp.normal_y, tp.normal_z);
      if (n.squaredNorm() < 0.5) continue;
      double r = n.dot(pw - Eigen::Vector3d(tp.x, tp.y, tp.z));
      double w = (std::fabs(r) <= 0.15) ? 1.0 : (0.15 / std::fabs(r));
      Eigen::Matrix<double, 1, 6> J;
      Eigen::Vector3d c = pw.cross(n);
      J << c.x(), c.y(), c.z(), n.x(), n.y(), n.z();
      H += w * (J.transpose() * J);
      g += w * (J.transpose() * r);
      r2_sum += r * r;
      used++;
    }
    last_H = H;
    last_used = used;
    last_r2_sum = r2_sum;
    if (used < 30) break;
    Eigen::Matrix<double, 6, 6> H_reg = H + 1e-4 * Eigen::Matrix<double, 6, 6>::Identity();
    Eigen::Matrix<double, 6, 1> dx = -H_reg.ldlt().solve(g);
    Eigen::Vector3d dw = dx.head<3>();
    Eigen::Vector3d dt = dx.tail<3>();
    double ang = dw.norm();
    Eigen::Matrix3d dR = Eigen::Matrix3d::Identity();
    if (ang > 1e-9) dR = Eigen::AngleAxisd(ang, dw / ang).toRotationMatrix();
    R = dR * R;
    t = dR * t + dt;
    if (ang < 1e-4 && dt.norm() < 1e-3) break;
  }

  int cnt = 0, inl = 0;
  double sq_sum = 0.0;
  for (size_t i = 0; i < src_pts.size(); i += step) {
    Eigen::Vector3d p = R * src_pts[i] + t;
    pcl::PointXYZ q(float(p.x()), float(p.y()), float(p.z()));
    if (tgt_tree.nearestKSearch(q, 1, idx, sqd) > 0) {
      cnt++;
      if (sqd[0] <= 0.09f) {
        inl++;
        sq_sum += sqd[0];
      }
    }
  }

  double sigma2 = (last_used > 0) ? std::max(0.06 * 0.06, last_r2_sum / static_cast<double>(last_used)) : 0.04;
  double eff_scale = (last_used > 0) ? (20.0 / static_cast<double>(last_used)) : 0.01;
  res.info_L = (eff_scale / sigma2) * last_H;
  res.info_L = 0.5 * (res.info_L + res.info_L.transpose());

  res.R = R;
  res.t = t;
  res.inlier_ratio_30cm = cnt ? (static_cast<double>(inl) / cnt) : 0.0;
  res.inlier_rmse_m = inl ? std::sqrt(sq_sum / inl) : 99.0;
  res.used_corrs = last_used;
  res.ms = std::chrono::duration<double, std::milli>(
               std::chrono::steady_clock::now() - t0).count();
  return res;
}

}  // namespace btc_slam
