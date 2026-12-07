#pragma once

#include "btc_slam/btc_compact_p0.h"

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/parallel_sort.h>
#include <yaml-cpp/yaml.h>
#include <zstd.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <execution>
#include <filesystem>
#include <fstream>
#include <numeric>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace btc_slam {

struct Pose6D {
  int64_t ns = 0;
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();

  Pose6D inverse() const {
    Pose6D out;
    out.ns = ns;
    out.R = R.transpose();
    out.t = -out.R * t;
    return out;
  }

  Pose6D compose(const Pose6D& rhs) const {
    Pose6D out;
    out.ns = rhs.ns ? rhs.ns : ns;
    out.R = R * rhs.R;
    out.t = R * rhs.t + t;
    return out;
  }
};

inline double yaw_of(const Eigen::Matrix3d& R) {
  return std::atan2(R(1, 0), R(0, 0));
}

inline void rot_to_rpy(const Eigen::Matrix3d& R, double& roll, double& pitch, double& yaw) {
  roll = std::atan2(R(2, 1), R(2, 2));
  pitch = std::atan2(-R(2, 0), std::hypot(R(2, 1), R(2, 2)));
  yaw = std::atan2(R(1, 0), R(0, 0));
}

inline Eigen::Matrix3d rpy_to_rot(double roll, double pitch, double yaw) {
  Eigen::AngleAxisd rz(yaw, Eigen::Vector3d::UnitZ());
  Eigen::AngleAxisd ry(pitch, Eigen::Vector3d::UnitY());
  Eigen::AngleAxisd rx(roll, Eigen::Vector3d::UnitX());
  return (rz * ry * rx).toRotationMatrix();
}

inline double wrap_pi(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a <= -M_PI) a += 2.0 * M_PI;
  return a;
}

inline double wrap_deg_180(double a) {
  while (a > 180.0) a -= 360.0;
  while (a <= -180.0) a += 360.0;
  return a;
}

inline double rot_err_deg(const Eigen::Matrix3d& R1, const Eigen::Matrix3d& R2) {
  double tr = (R1.transpose() * R2).trace();
  double c = std::clamp((tr - 1.0) * 0.5, -1.0, 1.0);
  return std::acos(c) * 180.0 / M_PI;
}

inline Eigen::Matrix3d skew3(const Eigen::Vector3d& v) {
  Eigen::Matrix3d S;
  S << 0.0, -v.z(), v.y(),
       v.z(), 0.0, -v.x(),
      -v.y(), v.x(), 0.0;
  return S;
}

inline Eigen::Matrix3d gravity_level_rot(const Eigen::Matrix3d& R_odom_body) {
  double y = yaw_of(R_odom_body);
  return Eigen::AngleAxisd(-y, Eigen::Vector3d::UnitZ()).toRotationMatrix();
}

// Extract PointXYZI from ROS2 PointCloud2 (already in base_link from fast_livo /lio/cloud_deskewed!)
inline std::vector<Eigen::Vector4f> extract_cloud_body(const sensor_msgs::msg::PointCloud2& msg) {
  const size_t n = static_cast<size_t>(msg.width) * static_cast<size_t>(msg.height);
  std::vector<Eigen::Vector4f> pts;
  pts.reserve(n);
  bool has_intensity = false;
  for (const auto& f : msg.fields) {
    if (f.name == "intensity") {
      has_intensity = true;
      break;
    }
  }
  sensor_msgs::PointCloud2ConstIterator<float> it_x(msg, "x");
  sensor_msgs::PointCloud2ConstIterator<float> it_y(msg, "y");
  sensor_msgs::PointCloud2ConstIterator<float> it_z(msg, "z");
  if (has_intensity) {
    sensor_msgs::PointCloud2ConstIterator<float> it_i(msg, "intensity");
    for (size_t k = 0; k < n; ++k, ++it_x, ++it_y, ++it_z, ++it_i) {
      float x = *it_x, y = *it_y, z = *it_z;
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
      pts.emplace_back(x, y, z, *it_i);
    }
  } else {
    for (size_t k = 0; k < n; ++k, ++it_x, ++it_y, ++it_z) {
      float x = *it_x, y = *it_y, z = *it_z;
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
      pts.emplace_back(x, y, z, 0.0f);
    }
  }
  return pts;
}

struct VoxelKey3 {
  int32_t x, y, z;
  bool operator==(const VoxelKey3& o) const { return x == o.x && y == o.y && z == o.z; }
};

struct VoxelKey3Hash {
  size_t operator()(const VoxelKey3& k) const {
    uint64_t h = uint64_t(uint32_t(k.x)) * 73856093ULL ^
                 uint64_t(uint32_t(k.y)) * 19349663ULL ^
                 uint64_t(uint32_t(k.z)) * 83492791ULL;
    return static_cast<size_t>(h);
  }
};

inline std::vector<Eigen::Vector3f> voxel_downsample(
    const std::vector<Eigen::Vector3f>& pts, float vs = 0.20f) {
  const size_t N = pts.size();
  if (N == 0) return {};
  const float inv = 1.0f / vs;

  // Fast cache-friendly sort-based voxel downsampler (zero unordered_map node allocations).
  // Packs 21-bit signed (kx, ky, kz) into uint64_t (supports +/- 1,048,575 voxels = +/- 209 km @ 0.20m).
  constexpr int64_t kBias = 1LL << 20;
  constexpr int64_t kLim = (1LL << 20) - 1;
  struct KeyIdx {
    uint64_t key;
    uint32_t idx;
  };
  std::vector<KeyIdx> items(N);
  std::atomic<bool> overflow{false};

  auto fill_range = [&](size_t b, size_t e) {
    bool local_ov = false;
    for (size_t i = b; i < e; ++i) {
      const auto& p = pts[i];
      int64_t kx = static_cast<int64_t>(std::floor(p.x() * inv));
      int64_t ky = static_cast<int64_t>(std::floor(p.y() * inv));
      int64_t kz = static_cast<int64_t>(std::floor(p.z() * inv));
      if (kx < -kLim || kx > kLim || ky < -kLim || ky > kLim || kz < -kLim || kz > kLim) {
        local_ov = true;
      }
      uint64_t k = (static_cast<uint64_t>(kx + kBias) << 42) |
                   (static_cast<uint64_t>(ky + kBias) << 21) |
                   static_cast<uint64_t>(kz + kBias);
      items[i] = KeyIdx{k, static_cast<uint32_t>(i)};
    }
    if (local_ov) overflow.store(true, std::memory_order_relaxed);
  };

  if (N > 65536) {
    tbb::parallel_for(tbb::blocked_range<size_t>(0, N, 16384),
                      [&](const tbb::blocked_range<size_t>& r) { fill_range(r.begin(), r.end()); });
  } else {
    fill_range(0, N);
  }

  if (!overflow.load(std::memory_order_relaxed)) {
    auto cmp = [](const KeyIdx& a, const KeyIdx& b) { return a.key < b.key; };
    if (N > 65536) {
      tbb::parallel_sort(items.begin(), items.end(), cmp);
    } else {
      std::sort(items.begin(), items.end(), cmp);
    }
    std::vector<Eigen::Vector3f> out;
    out.reserve(N / 3 + 64);
    size_t i = 0;
    while (i < N) {
      const uint64_t k = items[i].key;
      float sx = 0.0f, sy = 0.0f, sz = 0.0f;
      int cnt = 0;
      while (i < N && items[i].key == k) {
        const auto& p = pts[items[i].idx];
        sx += p.x();
        sy += p.y();
        sz += p.z();
        cnt++;
        i++;
      }
      const float c = 1.0f / static_cast<float>(cnt);
      out.emplace_back(sx * c, sy * c, sz * c);
    }
    return out;
  }

  // Fallback for extreme out-of-range coordinates
  struct Acc { float sx = 0, sy = 0, sz = 0; int cnt = 0; };
  std::unordered_map<VoxelKey3, Acc, VoxelKey3Hash> grid;
  grid.reserve(N / 4 + 64);
  for (const auto& p : pts) {
    VoxelKey3 k{
        static_cast<int32_t>(std::floor(p.x() * inv)),
        static_cast<int32_t>(std::floor(p.y() * inv)),
        static_cast<int32_t>(std::floor(p.z() * inv))};
    auto& a = grid[k];
    a.sx += p.x();
    a.sy += p.y();
    a.sz += p.z();
    a.cnt++;
  }
  std::vector<Eigen::Vector3f> out;
  out.reserve(grid.size());
  for (const auto& kv : grid) {
    float c = 1.0f / static_cast<float>(kv.second.cnt);
    out.emplace_back(kv.second.sx * c, kv.second.sy * c, kv.second.sz * c);
  }
  return out;
}

inline void build_normals_and_kdtree(
    const std::vector<Eigen::Vector3f>& pts,
    pcl::PointCloud<pcl::PointXYZ>::Ptr& xyz_out,
    pcl::PointCloud<pcl::PointXYZINormal>::Ptr& norm_out,
    pcl::KdTreeFLANN<pcl::PointXYZ>& tree_out,
    int k_nn = 12) {
  xyz_out.reset(new pcl::PointCloud<pcl::PointXYZ>());
  xyz_out->resize(pts.size());
  for (size_t i = 0; i < pts.size(); ++i) {
    xyz_out->points[i] = pcl::PointXYZ(pts[i].x(), pts[i].y(), pts[i].z());
  }
  norm_out.reset(new pcl::PointCloud<pcl::PointXYZINormal>());
  norm_out->resize(pts.size());
  if (pts.empty()) return;
  tree_out.setInputCloud(xyz_out);
  std::vector<size_t> idxs(pts.size());
  std::iota(idxs.begin(), idxs.end(), 0);
  std::for_each(std::execution::par_unseq, idxs.begin(), idxs.end(), [&](size_t i) {
    std::vector<int> nn(k_nn);
    std::vector<float> sqd(k_nn);
    const auto& p = xyz_out->points[i];
    pcl::PointXYZINormal pn;
    pn.x = p.x; pn.y = p.y; pn.z = p.z;
    pn.normal_x = pn.normal_y = pn.normal_z = 0.0f;
    int found = tree_out.nearestKSearch(p, k_nn, nn, sqd);
    if (found >= 6) {
      Eigen::Vector3d mu = Eigen::Vector3d::Zero();
      for (int j = 0; j < found; ++j) {
        int id = nn[j];
        mu += Eigen::Vector3d(xyz_out->points[id].x, xyz_out->points[id].y, xyz_out->points[id].z);
      }
      mu /= static_cast<double>(found);
      Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
      for (int j = 0; j < found; ++j) {
        int id = nn[j];
        Eigen::Vector3d d(xyz_out->points[id].x - mu.x(),
                          xyz_out->points[id].y - mu.y(),
                          xyz_out->points[id].z - mu.z());
        cov += d * d.transpose();
      }
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
      Eigen::Vector3d n = es.eigenvectors().col(0);
      pn.normal_x = static_cast<float>(n.x());
      pn.normal_y = static_cast<float>(n.y());
      pn.normal_z = static_cast<float>(n.z());
    }
    norm_out->points[i] = pn;
  });
}

// ==================== Filesystem Helpers ====================

inline void hard_link_or_copy_file(const std::string& src, const std::string& dst) {
  if (!std::filesystem::exists(src)) return;
  if (std::filesystem::exists(dst)) {
    std::error_code eq_ec;
    if (std::filesystem::equivalent(src, dst, eq_ec) && !eq_ec) return;
    std::filesystem::remove(dst);
  }
  std::error_code ec;
  std::filesystem::create_hard_link(src, dst, ec);
  if (ec) {
    std::filesystem::copy_file(src, dst, std::filesystem::copy_options::overwrite_existing);
  }
}

// ==================== ZSTD Helpers ====================

template <typename T>
inline void append_pod(std::vector<uint8_t>& buf, const T& v) {
  const uint8_t* p = reinterpret_cast<const uint8_t*>(&v);
  buf.insert(buf.end(), p, p + sizeof(T));
}

template <typename T>
inline bool read_pod(const std::vector<uint8_t>& buf, size_t& off, T& v) {
  if (off + sizeof(T) > buf.size()) return false;
  std::memcpy(&v, buf.data() + off, sizeof(T));
  off += sizeof(T);
  return true;
}

inline size_t write_zstd_file(const std::string& path, const std::vector<uint8_t>& raw, int level = 3) {
  size_t bound = ZSTD_compressBound(raw.size());
  std::vector<uint8_t> comp(bound);
  size_t csz = ZSTD_compress(comp.data(), bound, raw.data(), raw.size(), level);
  if (ZSTD_isError(csz)) {
    throw std::runtime_error(std::string("ZSTD_compress failed: ") + ZSTD_getErrorName(csz));
  }
  std::string tmp = path + ".tmp";
  {
    std::ofstream fout(tmp, std::ios::binary);
    if (!fout) throw std::runtime_error("Cannot write " + tmp);
    fout.write(reinterpret_cast<const char*>(comp.data()), static_cast<std::streamsize>(csz));
  }
  std::filesystem::rename(tmp, path);
  return csz;
}

inline std::vector<uint8_t> read_zstd_file(const std::string& path) {
  std::ifstream fin(path, std::ios::binary | std::ios::ate);
  if (!fin) throw std::runtime_error("Cannot open " + path);
  size_t csz = static_cast<size_t>(fin.tellg());
  fin.seekg(0);
  std::vector<uint8_t> comp(csz);
  fin.read(reinterpret_cast<char*>(comp.data()), static_cast<std::streamsize>(csz));
  unsigned long long rsz = ZSTD_getFrameContentSize(comp.data(), csz);
  if (rsz == ZSTD_CONTENTSIZE_ERROR || rsz == ZSTD_CONTENTSIZE_UNKNOWN) {
    throw std::runtime_error("Invalid ZSTD frame content size in " + path);
  }
  std::vector<uint8_t> raw(static_cast<size_t>(rsz));
  size_t dsz = ZSTD_decompress(raw.data(), raw.size(), comp.data(), csz);
  if (ZSTD_isError(dsz) || dsz != raw.size()) {
    throw std::runtime_error(std::string("ZSTD_decompress failed: ") + ZSTD_getErrorName(dsz));
  }
  return raw;
}

// ==================== Compact BTC Map IO ====================

inline void save_compact_map_world(
    const std::string& path,
    const std::vector<Pose6D>& kf_poses,
    const std::vector<pcl::PointCloud<pcl::PointXYZINormal>::Ptr>& planes_w,
    const std::vector<std::vector<BinaryDescriptor>>& bins_w,
    float spacing_m, uint32_t db_frames) {
  std::string tmp = path + ".tmp";
  std::ofstream f(tmp, std::ios::binary);
  if (!f) throw std::runtime_error("Cannot write compact BTC map: " + tmp);
  const char magic[8] = {'B', 'T', 'C', 'P', '0', 'M', '0', '1'};
  uint32_t n_kf = static_cast<uint32_t>(kf_poses.size());
  f.write(magic, 8);
  f.write(reinterpret_cast<const char*>(&n_kf), 4);
  f.write(reinterpret_cast<const char*>(&spacing_m), 4);
  f.write(reinterpret_cast<const char*>(&db_frames), 4);
  for (uint32_t k = 0; k < n_kf; ++k) {
    f.write(reinterpret_cast<const char*>(&kf_poses[k].ns), 8);
    double t3[3] = {kf_poses[k].t.x(), kf_poses[k].t.y(), kf_poses[k].t.z()};
    Eigen::Quaterniond q(kf_poses[k].R);
    q.normalize();
    double q4[4] = {q.x(), q.y(), q.z(), q.w()};
    f.write(reinterpret_cast<const char*>(t3), sizeof(t3));
    f.write(reinterpret_cast<const char*>(q4), sizeof(q4));
    const auto& pl = planes_w[k];
    uint32_t np = static_cast<uint32_t>(pl ? pl->size() : 0);
    f.write(reinterpret_cast<const char*>(&np), 4);
    for (uint32_t i = 0; i < np; ++i) {
      const auto& p = pl->points[i];
      float v[6] = {p.x, p.y, p.z, p.normal_x, p.normal_y, p.normal_z};
      f.write(reinterpret_cast<const char*>(v), sizeof(v));
    }
    const auto& bins = bins_w[k];
    uint32_t nb = static_cast<uint32_t>(bins.size());
    f.write(reinterpret_cast<const char*>(&nb), 4);
    for (const auto& b : bins) {
      float xyz[3] = {static_cast<float>(b.location_.x()),
                      static_cast<float>(b.location_.y()),
                      static_cast<float>(b.location_.z())};
      f.write(reinterpret_cast<const char*>(xyz), sizeof(xyz));
      f.write(reinterpret_cast<const char*>(&b.summary_), 1);
      f.write(reinterpret_cast<const char*>(&b.occupy_mask_), 8);
    }
  }
  f.close();
  std::filesystem::rename(tmp, path);
}

inline double load_compact_map_world(
    const std::string& path,
    std::vector<Pose6D>& kf_poses,
    BtcDescManager& mgr) {
  auto t0 = std::chrono::steady_clock::now();
  std::ifstream f(path, std::ios::binary);
  if (!f) throw std::runtime_error("Cannot open compact BTC map: " + path);
  char magic[8];
  uint32_t n_kf = 0, db_frames = 0;
  float spacing_m = 0;
  f.read(magic, 8);
  if (std::memcmp(magic, "BTCP0M01", 8) != 0) {
    throw std::runtime_error("Invalid BTC compact map magic in " + path);
  }
  f.read(reinterpret_cast<char*>(&n_kf), 4);
  f.read(reinterpret_cast<char*>(&spacing_m), 4);
  f.read(reinterpret_cast<char*>(&db_frames), 4);
  kf_poses.clear();
  kf_poses.reserve(n_kf);
  mgr.plane_cloud_vec_.clear();
  mgr.history_binary_list_.clear();
  mgr.data_base_.clear();
  for (uint32_t k = 0; k < n_kf; ++k) {
    Pose6D pose;
    double t3[3], q4[4];
    f.read(reinterpret_cast<char*>(&pose.ns), 8);
    f.read(reinterpret_cast<char*>(t3), sizeof(t3));
    f.read(reinterpret_cast<char*>(q4), sizeof(q4));
    pose.t = Eigen::Vector3d(t3[0], t3[1], t3[2]);
    pose.R = Eigen::Quaterniond(q4[3], q4[0], q4[1], q4[2]).normalized().toRotationMatrix();
    kf_poses.push_back(pose);

    uint32_t np = 0;
    f.read(reinterpret_cast<char*>(&np), 4);
    pcl::PointCloud<pcl::PointXYZINormal>::Ptr pl(new pcl::PointCloud<pcl::PointXYZINormal>());
    pl->reserve(np);
    for (uint32_t i = 0; i < np; ++i) {
      float v[6];
      f.read(reinterpret_cast<char*>(v), sizeof(v));
      pcl::PointXYZINormal pt;
      pt.x = v[0]; pt.y = v[1]; pt.z = v[2];
      pt.normal_x = v[3]; pt.normal_y = v[4]; pt.normal_z = v[5];
      pl->push_back(pt);
    }
    mgr.plane_cloud_vec_.push_back(pl);

    uint32_t nb = 0;
    f.read(reinterpret_cast<char*>(&nb), 4);
    std::vector<BinaryDescriptor> bins(nb);
    for (uint32_t i = 0; i < nb; ++i) {
      float xyz[3];
      f.read(reinterpret_cast<char*>(xyz), sizeof(xyz));
      f.read(reinterpret_cast<char*>(&bins[i].summary_), 1);
      f.read(reinterpret_cast<char*>(&bins[i].occupy_mask_), 8);
      bins[i].location_ = Eigen::Vector3d(xyz[0], xyz[1], xyz[2]);
    }
    mgr.history_binary_list_.push_back(std::move(bins));
  }
  mgr.RebuildDatabaseFromHistory();
  return std::chrono::duration<double, std::milli>(
             std::chrono::steady_clock::now() - t0).count();
}

// ==================== Extrinsics YAML Parser ====================

struct ExtrinsicsSet {
  Eigen::Matrix3d R_base_cam = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t_base_cam = Eigen::Vector3d::Zero();
  bool has_cam = false;
};

inline ExtrinsicsSet load_extrinsics_yaml(const std::string& path) {
  ExtrinsicsSet out;
  if (path.empty() || !std::filesystem::exists(path)) return out;
  YAML::Node doc = YAML::LoadFile(path);
  if (!doc["transforms"] || !doc["transforms"].IsSequence()) return out;
  for (const auto& tr : doc["transforms"]) {
    std::string child = tr["child"].as<std::string>("");
    if (child == "camera_color_optical_frame") {
      auto t = tr["translation"];
      auto q = tr["quaternion"];
      out.t_base_cam = Eigen::Vector3d(t[0].as<double>(), t[1].as<double>(), t[2].as<double>());
      Eigen::Quaterniond quat(q[3].as<double>(), q[0].as<double>(), q[1].as<double>(), q[2].as<double>());
      quat.normalize();
      out.R_base_cam = quat.toRotationMatrix();
      out.has_cam = true;
    }
  }
  return out;
}

}  // namespace btc_slam
