#include "foliage_filter.h"

#include <Eigen/Dense>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>

namespace fast_livo {

namespace {

constexpr float kPi = 3.14159265358979323846f;

constexpr float kJt128ElevDeg[128] = {
    -4.623f, -3.693f, -2.496f, -1.640f, -0.561f,  0.239f,  1.146f,  1.965f,
     2.846f,  3.699f,  4.480f,  5.361f,  6.100f,  6.914f,  7.691f,  8.465f,
     9.231f,  9.947f, 10.737f, 11.438f, 12.188f, 12.868f, 13.636f, 14.333f,
    15.182f, 15.946f, 16.570f, 17.338f, 17.943f, 18.706f, 19.345f, 20.013f,
    20.715f, 21.357f, 22.064f, 22.697f, 23.404f, 24.026f, 24.735f, 25.346f,
    26.033f, 26.719f, 27.355f, 28.027f, 28.673f, 29.329f, 29.985f, 30.626f,
    31.309f, 31.947f, 32.619f, 33.238f, 33.927f, 34.526f, 35.231f, 35.811f,
    36.494f, 37.175f, 37.795f, 38.460f, 39.093f, 39.741f, 40.391f, 41.015f,
    41.705f, 42.340f, 43.003f, 43.621f, 44.300f, 44.896f, 45.597f, 46.165f,
    46.868f, 47.595f, 48.160f, 48.864f, 49.460f, 50.132f, 50.769f, 51.401f,
    52.092f, 52.675f, 53.396f, 53.942f, 54.704f, 55.209f, 56.015f, 56.475f,
    57.304f, 58.068f, 58.616f, 59.335f, 59.934f, 60.598f, 61.258f, 61.858f,
    62.589f, 63.182f, 63.929f, 64.444f, 65.278f, 65.707f, 66.640f, 66.970f,
    67.979f, 69.070f, 69.360f, 70.300f, 70.759f, 71.523f, 72.177f, 72.730f,
    73.642f, 74.684f, 75.095f, 75.834f, 76.575f, 76.912f, 78.082f, 77.886f,
    79.486f, 80.929f, 82.346f, 83.676f, 85.003f, 86.682f, 88.404f, 88.915f
};

inline float fast_atan2f(float y, float x) noexcept {
  constexpr float kPi2 = 1.57079632679f;
  if (x == 0.0f) return (y > 0.0f) ? kPi2 : ((y < 0.0f) ? -kPi2 : 0.0f);
  const float abs_y = std::fabs(y) + 1e-10f;
  float r, angle;
  if (x >= 0.0f) {
    r = (x - abs_y) / (x + abs_y);
    angle = 0.78539816f - 0.9817f * r + 0.1963f * r * r * r;
  } else {
    r = (x + abs_y) / (abs_y - x);
    angle = 2.35619449f - 0.9817f * r + 0.1963f * r * r * r;
  }
  return (y < 0.0f) ? -angle : angle;
}

inline int wrap_col(int c, int cols) noexcept {
  if (c < 0) return c + cols;
  if (c >= cols) return c - cols;
  return c;
}

struct CovAccum {
  double ox = 0.0, oy = 0.0, oz = 0.0;
  int count = 0;
  double sx = 0.0, sy = 0.0, sz = 0.0;
  double sxx = 0.0, sxy = 0.0, sxz = 0.0, syy = 0.0, syz = 0.0, szz = 0.0;

  void reset(double origin_x, double origin_y, double origin_z) noexcept {
    ox = origin_x;
    oy = origin_y;
    oz = origin_z;
    count = 0;
    sx = sy = sz = 0.0;
    sxx = sxy = sxz = syy = syz = szz = 0.0;
  }

  inline void add(float x, float y, float z) noexcept {
    const double dx = static_cast<double>(x) - ox;
    const double dy = static_cast<double>(y) - oy;
    const double dz = static_cast<double>(z) - oz;
    ++count;
    sx += dx;
    sy += dy;
    sz += dz;
    sxx += dx * dx;
    sxy += dx * dy;
    sxz += dx * dz;
    syy += dy * dy;
    syz += dy * dz;
    szz += dz * dz;
  }

  struct PcaResult {
    bool valid = false;
    Eigen::Vector3f mean;
    Eigen::Vector3f normal;
    Eigen::Vector3f axis;
    float l1 = 0.0f, l2 = 0.0f, l3 = 0.0f;
  };

  PcaResult solve() const noexcept {
    PcaResult res;
    if (count < 3) return res;
    const double inv_n = 1.0 / static_cast<double>(count);
    const double mx = sx * inv_n;
    const double my = sy * inv_n;
    const double mz = sz * inv_n;
    Eigen::Matrix3d cov;
    cov(0, 0) = sxx * inv_n - mx * mx;
    cov(0, 1) = cov(1, 0) = sxy * inv_n - mx * my;
    cov(0, 2) = cov(2, 0) = sxz * inv_n - mx * mz;
    cov(1, 1) = syy * inv_n - my * my;
    cov(1, 2) = cov(2, 1) = syz * inv_n - my * mz;
    cov(2, 2) = szz * inv_n - mz * mz;

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es;
    es.computeDirect(cov, Eigen::ComputeEigenvectors);
    const Eigen::Vector3d ev = es.eigenvalues();
    res.l3 = static_cast<float>(std::max(0.0, ev[0]));
    res.l2 = static_cast<float>(std::max(0.0, ev[1]));
    res.l1 = static_cast<float>(std::max(0.0, ev[2]));
    res.mean = Eigen::Vector3f(static_cast<float>(ox + mx),
                               static_cast<float>(oy + my),
                               static_cast<float>(oz + mz));
    res.normal = es.eigenvectors().col(0).cast<float>();
    res.axis = es.eigenvectors().col(2).cast<float>();
    res.valid = true;
    return res;
  }
};

}  // namespace

FoliageFilter::FoliageFilter(const FoliageFilterConfig &cfg) : cfg_(cfg) {
  ensureWorkspace();
}

void FoliageFilter::setConfig(const FoliageFilterConfig &cfg) {
  cfg_ = cfg;
  ensureWorkspace();
}

void FoliageFilter::ensureWorkspace() {
  const int new_grid = cfg_.rows * cfg_.cols;
  if (new_grid != grid_size_) {
    grid_size_ = new_grid;
    px_.resize(grid_size_);
    py_.resize(grid_size_);
    pz_.resize(grid_size_);
    pr_.resize(grid_size_);
    cell_pt_.resize(grid_size_);
    cell_label_.resize(grid_size_);
    cell_tried_.resize(grid_size_);
    visit_stamp_.assign(grid_size_, 0);
    cur_visit_id_ = 1;
    bfs_queue_.reserve(grid_size_);
    region_cells_.reserve(grid_size_);
  }
  col_step_.resize(cfg_.rows, 1);
  for (int r = 0; r < cfg_.rows; ++r) {
    float elev_deg = (cfg_.rows == 128) ? kJt128ElevDeg[r]
                                        : (-5.0f + 94.0f * static_cast<float>(r) / std::max(1, cfg_.rows - 1));
    const float ce = std::cos(elev_deg * (kPi / 180.0f));
    const int st = (ce > 0.25f) ? static_cast<int>(std::lround(1.0f / ce)) : 4;
    col_step_[r] = std::clamp(st, 1, 4);
  }
}

void FoliageFilter::runGroundChannel() {
  has_ground_plane_ = false;
  est_ground_z_ = -0.30f;

  const int rows = cfg_.rows;
  const int cols = cfg_.cols;
  const int max_r = std::min(rows - 1, cfg_.ground_max_row);

  constexpr int kBins = 40;
  int hist[kBins] = {};
  const float z_lo = cfg_.ground_seed_z_min;
  const float z_hi = cfg_.ground_seed_z_max;
  const float inv_bin = static_cast<float>(kBins) / std::max(0.1f, z_hi - z_lo);

  int low_count = 0;
  for (int r = 0; r <= max_r; ++r) {
    const int base = r * cols;
    for (int c = 0; c < cols; ++c) {
      const int idx = base + c;
      if (cell_pt_[idx] < 0 || pr_[idx] > cfg_.ground_seed_max_r) continue;
      const float z = pz_[idx];
      if (z < z_lo || z > z_hi) continue;
      int b = std::clamp(static_cast<int>((z - z_lo) * inv_bin), 0, kBins - 1);
      ++hist[b];
      ++low_count;
    }
  }
  if (low_count < 30) return;

  int best_bin = 0, best_val = -1;
  for (int b = 0; b < kBins; ++b) {
    int v = hist[b] + (b > 0 ? hist[b - 1] : 0) + (b + 1 < kBins ? hist[b + 1] : 0);
    if (v > best_val) {
      best_val = v;
      best_bin = b;
    }
  }
  const float z_mode = z_lo + (best_bin + 0.5f) / inv_bin;

  CovAccum acc;
  acc.reset(0.0, 0.0, static_cast<double>(z_mode));
  for (int r = 0; r <= max_r; ++r) {
    const int base = r * cols;
    for (int c = 0; c < cols; ++c) {
      const int idx = base + c;
      if (cell_pt_[idx] < 0 || pr_[idx] > cfg_.ground_seed_max_r) continue;
      if (std::fabs(pz_[idx] - z_mode) <= 0.20f) {
        acc.add(px_[idx], py_[idx], pz_[idx]);
      }
    }
  }
  auto pf = acc.solve();
  if (!pf.valid || std::fabs(pf.normal.z()) < cfg_.ground_min_nz) return;
  if (pf.normal.z() < 0.0f) pf.normal = -pf.normal;

  CovAccum acc2;
  acc2.reset(pf.mean.x(), pf.mean.y(), pf.mean.z());
  for (int r = 0; r <= max_r; ++r) {
    const int base = r * cols;
    for (int c = 0; c < cols; ++c) {
      const int idx = base + c;
      if (cell_pt_[idx] < 0 || pr_[idx] > 25.0f) continue;
      const float d = (px_[idx] - pf.mean.x()) * pf.normal.x() +
                      (py_[idx] - pf.mean.y()) * pf.normal.y() +
                      (pz_[idx] - pf.mean.z()) * pf.normal.z();
      if (std::fabs(d) <= 0.10f) {
        acc2.add(px_[idx], py_[idx], pz_[idx]);
      }
    }
  }
  auto pf2 = acc2.solve();
  if (pf2.valid && std::fabs(pf2.normal.z()) >= cfg_.ground_min_nz) {
    if (pf2.normal.z() < 0.0f) pf2.normal = -pf2.normal;
    pf = pf2;
  }

  ground_nx_ = pf.normal.x();
  ground_ny_ = pf.normal.y();
  ground_nz_ = pf.normal.z();
  ground_mx_ = pf.mean.x();
  ground_my_ = pf.mean.y();
  ground_mz_ = pf.mean.z();
  est_ground_z_ = ground_mz_;
  has_ground_plane_ = true;

  const int scan_max_r = std::min(rows - 1, max_r + 6);
  for (int r = 0; r <= scan_max_r; ++r) {
    const int base = r * cols;
    for (int c = 0; c < cols; ++c) {
      const int idx = base + c;
      if (cell_pt_[idx] < 0) continue;
      const float dist = std::fabs((px_[idx] - ground_mx_) * ground_nx_ +
                                   (py_[idx] - ground_my_) * ground_ny_ +
                                   (pz_[idx] - ground_mz_) * ground_nz_);
      const float tol = std::max(cfg_.ground_tol_min, cfg_.ground_tol_rel * pr_[idx]);
      if (dist <= tol) {
        cell_label_[idx] = FOLIAGE_GROUND;
      }
    }
  }
}

void FoliageFilter::runPlaneChannel() {
  const int rows = cfg_.rows;
  const int cols = cfg_.cols;
  const int hw = cfg_.plane_seed_half_w;

  std::memset(cell_tried_.data(), 0, cell_tried_.size());

  float wx[64], wy[64], wz[64];
  static constexpr int kDr[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
  static constexpr int kDc[8] = {-1, 0, 1, -1, 1, -1, 0, 1};

  for (int r0 = 2; r0 < rows - 1; r0 += cfg_.plane_seed_row_step) {
    const int cstep = col_step_[r0];
    const int col_stride = std::max(1, cfg_.plane_seed_col_step * cstep);
    const int r_lo = std::max(0, r0 - hw);
    const int r_hi = std::min(rows - 1, r0 + hw);

    for (int c0 = 0; c0 < cols; c0 += col_stride) {
      const int seed_cell = r0 * cols + c0;
      if (cell_pt_[seed_cell] < 0 || cell_label_[seed_cell] != FOLIAGE_DROPPED ||
          cell_tried_[seed_cell]) {
        continue;
      }

      const float d0 = pr_[seed_cell];
      const float sx0 = px_[seed_cell], sy0 = py_[seed_cell], sz0 = pz_[seed_cell];
      const float d_gate = std::max(0.45f, cfg_.plane_seed_depth_gate_rel * d0);
      const float sig = std::max(cfg_.plane_seed_sigma_min, cfg_.plane_seed_sigma_rel * d0);
      const float max_l3 = sig * sig;

      CovAccum seed_acc;
      seed_acc.reset(sx0, sy0, sz0);
      int n_valid = 0;

      for (int nr = r_lo; nr <= r_hi; ++nr) {
        const int rbase = nr * cols;
        for (int k = -hw; k <= hw; ++k) {
          const int nc = wrap_col(c0 + k * cstep, cols);
          const int ncell = rbase + nc;
          if (cell_pt_[ncell] < 0) continue;
          wx[n_valid] = px_[ncell];
          wy[n_valid] = py_[ncell];
          wz[n_valid] = pz_[ncell];
          ++n_valid;
          if (cell_label_[ncell] == FOLIAGE_DROPPED && std::fabs(pr_[ncell] - d0) <= d_gate) {
            seed_acc.add(px_[ncell], py_[ncell], pz_[ncell]);
          }
        }
      }

      const int req_seed_pts = (d0 > 18.0f) ? std::max(5, cfg_.plane_seed_min_pts - 2)
                                            : cfg_.plane_seed_min_pts;
      if (seed_acc.count < req_seed_pts) continue;

      auto spf = seed_acc.solve();
      if (!spf.valid || spf.l3 > max_l3) continue;
      const float l1_safe = std::max(1e-6f, spf.l1);
      if (spf.l3 / l1_safe > cfg_.plane_seed_max_scat) continue;
      if (spf.l2 / l1_safe < cfg_.plane_seed_min_l2_l1) continue;

      const float seed_ptol = std::max(0.055f, 0.005f * d0);
      int pinl = 0;
      for (int j = 0; j < n_valid; ++j) {
        const float pd = std::fabs((wx[j] - spf.mean.x()) * spf.normal.x() +
                                   (wy[j] - spf.mean.y()) * spf.normal.y() +
                                   (wz[j] - spf.mean.z()) * spf.normal.z());
        if (pd <= seed_ptol) ++pinl;
      }
      if (static_cast<float>(pinl) < cfg_.plane_seed_inlier_ratio * static_cast<float>(n_valid)) {
        continue;
      }

      ++cur_visit_id_;
      if (cur_visit_id_ == 0) {
        std::memset(visit_stamp_.data(), 0, visit_stamp_.size() * sizeof(uint32_t));
        cur_visit_id_ = 1;
      }
      const uint32_t vid = cur_visit_id_;

      bfs_queue_.clear();
      region_cells_.clear();

      CovAccum reg_acc;
      reg_acc.reset(sx0, sy0, sz0);

      Eigen::Vector3f cur_mean = spf.mean;
      Eigen::Vector3f cur_norm = spf.normal;
      const Eigen::Vector3f seed_norm = spf.normal;
      bool locked = false;

      visit_stamp_[seed_cell] = vid;
      bfs_queue_.push_back(seed_cell);
      region_cells_.push_back(seed_cell);
      reg_acc.add(sx0, sy0, sz0);
      double r_sum = d0;
      int near_violations = 0;

      size_t q_head = 0;
      while (q_head < bfs_queue_.size()) {
        const int cur = bfs_queue_[q_head++];
        const int cr = cur / cols;
        const int cc = cur - cr * cols;
        const int cs = col_step_[cr];

        const float cx = px_[cur], cy = py_[cur], cz = pz_[cur], cd = pr_[cur];
        const float max_step = std::max(cfg_.plane_grow_step_min, cfg_.plane_grow_step_rel * cd);
        const float max_step2 = max_step * max_step;
        const float viol_gate = std::max(0.80f, 0.08f * cd);
        const float viol_gate2 = viol_gate * viol_gate;

        for (int k = 0; k < 8; ++k) {
          int nr = cr + kDr[k];
          if (nr < 0 || nr >= rows) continue;
          int nc = wrap_col(cc + kDc[k] * cs, cols);
          int ncell = nr * cols + nc;

          if (cell_pt_[ncell] < 0) {
            const int nr2 = cr + 2 * kDr[k];
            if (nr2 < 0 || nr2 >= rows) continue;
            const int nc2 = wrap_col(cc + 2 * kDc[k] * cs, cols);
            ncell = nr2 * cols + nc2;
            if (cell_pt_[ncell] < 0) continue;
          }

          if (visit_stamp_[ncell] == vid || cell_label_[ncell] != FOLIAGE_DROPPED) continue;

          const float dx = px_[ncell] - cx;
          const float dy = py_[ncell] - cy;
          const float dz = pz_[ncell] - cz;
          const float d3_2 = dx * dx + dy * dy + dz * dz;
          if (d3_2 > max_step2) continue;

          const float nd = pr_[ncell];
          const float ptol = std::max(cfg_.plane_grow_tol_min, cfg_.plane_grow_tol_rel * nd);
          const float pdist = std::fabs((px_[ncell] - cur_mean.x()) * cur_norm.x() +
                                        (py_[ncell] - cur_mean.y()) * cur_norm.y() +
                                        (pz_[ncell] - cur_mean.z()) * cur_norm.z());

          if (pdist <= ptol) {
            visit_stamp_[ncell] = vid;
            bfs_queue_.push_back(ncell);
            region_cells_.push_back(ncell);
            reg_acc.add(px_[ncell], py_[ncell], pz_[ncell]);
            r_sum += nd;

            if (!locked && (reg_acc.count == 25 || reg_acc.count == 80 ||
                            reg_acc.count == cfg_.plane_lock_count)) {
              auto upf = reg_acc.solve();
              if (upf.valid &&
                  std::fabs(upf.normal.dot(seed_norm)) >= cfg_.plane_normal_lock_cos &&
                  std::sqrt(upf.l3) <= ptol * 1.15f) {
                cur_mean = upf.mean;
                cur_norm = upf.normal;
              } else {
                locked = true;
              }
              if (reg_acc.count >= cfg_.plane_lock_count) locked = true;
            }
          } else if (d3_2 <= viol_gate2) {
            visit_stamp_[ncell] = vid;
            ++near_violations;
          }
        }
      }

      for (int32_t cidx : region_cells_) {
        cell_tried_[cidx] = 1;
      }

      const auto gpf = reg_acc.solve();
      if (!gpf.valid) continue;

      const float r_mean = static_cast<float>(r_sum / static_cast<double>(reg_acc.count));
      const float z_mean = gpf.mean.z();
      const float abs_nz = std::fabs(gpf.normal.z());
      const float rms = std::sqrt(gpf.l3);
      const float len1 = 3.4641f * std::sqrt(gpf.l1);
      const float len2 = 3.4641f * std::sqrt(gpf.l2);
      const float area = len1 * len2;
      const float scat = gpf.l3 / std::max(1e-6f, gpf.l1);
      const float cohesion = static_cast<float>(reg_acc.count) /
                             static_cast<float>(reg_acc.count + near_violations);

      bool accept = false;
      const int min_pts_far = (r_mean > 20.0f) ? 8 : 12;

      if (abs_nz <= cfg_.wall_max_nz) {
        const bool high_wall = (z_mean > cfg_.wall_high_z);
        const float max_rms = std::max(
            high_wall ? cfg_.wall_high_max_rms_min : cfg_.wall_max_rms_min,
            cfg_.wall_max_rms_rel * r_mean);
        const float min_coh = high_wall ? cfg_.wall_high_min_cohesion : cfg_.wall_min_cohesion;
        const float min_area = !high_wall ? cfg_.wall_min_area
                                          : (r_mean < cfg_.wall_high_near_r
                                                 ? cfg_.wall_high_near_min_area
                                                 : cfg_.wall_high_far_min_area);
        const float min_len1 = (high_wall && r_mean < cfg_.wall_high_near_r)
                                   ? cfg_.wall_high_near_min_len1
                                   : cfg_.wall_min_len1;
        accept = (reg_acc.count >= min_pts_far) &&
                 (area >= min_area) &&
                 (len1 >= min_len1) &&
                 (len2 >= cfg_.wall_min_len2) &&
                 (rms <= max_rms) &&
                 (scat <= 0.015f) &&
                 (cohesion >= min_coh);
      } else if (z_mean <= cfg_.low_plane_max_z) {
        const float max_rms = std::max(cfg_.low_plane_max_rms_min, cfg_.wall_max_rms_rel * r_mean);
        accept = (reg_acc.count >= 10) &&
                 (area >= cfg_.low_plane_min_area) &&
                 (len1 >= cfg_.low_plane_min_len1) &&
                 (rms <= max_rms) &&
                 (scat <= 0.018f) &&
                 (cohesion >= cfg_.low_plane_min_cohesion);
      } else {
        const float max_rms = std::max(cfg_.high_plane_max_rms_min, 0.0022f * r_mean);
        accept = (reg_acc.count >= 25) &&
                 (area >= cfg_.high_plane_min_area) &&
                 (len1 >= cfg_.high_plane_min_len1) &&
                 (len2 >= cfg_.high_plane_min_len2) &&
                 (rms <= max_rms) &&
                 (scat <= 0.007f) &&
                 (cohesion >= cfg_.high_plane_min_cohesion);
      }

      if (accept) {
        for (int32_t cidx : region_cells_) {
          cell_label_[cidx] = FOLIAGE_PLANE;
        }
      }
    }
  }
}

void FoliageFilter::runTrunkChannel() {
  const int rows = cfg_.rows;
  const int cols = cfg_.cols;
  const float seed_max_z = est_ground_z_ + cfg_.trunk_seed_max_z_above_ground;
  const float r_max2 = cfg_.trunk_max_radius * cfg_.trunk_max_radius;
  const int seed_max_row = std::min(rows - 1, 70);  // trunks/poles always start below elev ~50 deg

  std::memset(cell_tried_.data(), 0, cell_tried_.size());

  static constexpr int kDr[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
  static constexpr int kDc[8] = {-1, 0, 1, -1, 1, -1, 0, 1};

  for (int r0 = 0; r0 <= seed_max_row; r0 += 2) {
    const int base = r0 * cols;
    for (int c0 = 0; c0 < cols; c0 += 2) {
      const int seed_cell = base + c0;
      if (cell_pt_[seed_cell] < 0 || cell_label_[seed_cell] != FOLIAGE_DROPPED ||
          cell_tried_[seed_cell]) {
        continue;
      }
      if (pz_[seed_cell] > seed_max_z) continue;

      ++cur_visit_id_;
      if (cur_visit_id_ == 0) {
        std::memset(visit_stamp_.data(), 0, visit_stamp_.size() * sizeof(uint32_t));
        cur_visit_id_ = 1;
      }
      const uint32_t vid = cur_visit_id_;

      bfs_queue_.clear();
      region_cells_.clear();

      const float sx0 = px_[seed_cell], sy0 = py_[seed_cell], sz0 = pz_[seed_cell];
      CovAccum acc;
      acc.reset(sx0, sy0, sz0);

      Eigen::Vector3f axis_p(sx0, sy0, sz0);
      Eigen::Vector3f axis_u(0.0f, 0.0f, 1.0f);

      visit_stamp_[seed_cell] = vid;
      bfs_queue_.push_back(seed_cell);
      region_cells_.push_back(seed_cell);
      acc.add(sx0, sy0, sz0);

      int radial_rejects_low = 0;   // close 3D neighbors outside trunk radius in lower stem -> bush/canopy detector!
      const float low_stem_z_lim = sz0 + 1.8f;

      size_t q_head = 0;
      while (q_head < bfs_queue_.size()) {
        const int cur = bfs_queue_[q_head++];
        const int cr = cur / cols;
        const int cc = cur - cr * cols;
        const int cs = col_step_[cr];
        const float cx = px_[cur], cy = py_[cur], cz = pz_[cur], cd = pr_[cur];
        const float step_lim = std::max(cfg_.trunk_step_min, cfg_.trunk_step_rel * cd);
        const float step_lim2 = step_lim * step_lim;

        for (int k = 0; k < 8; ++k) {
          int nr = cr + kDr[k];
          if (nr < 0 || nr >= rows) continue;
          int nc = wrap_col(cc + kDc[k] * cs, cols);
          int ncell = nr * cols + nc;

          // Bridge 1 empty ring vertically along the stem
          if (cell_pt_[ncell] < 0 && kDr[k] != 0) {
            const int nr2 = cr + 2 * kDr[k];
            if (nr2 < 0 || nr2 >= rows) continue;
            ncell = nr2 * cols + nc;
            if (cell_pt_[ncell] < 0) continue;
          }

          if (cell_pt_[ncell] < 0 || visit_stamp_[ncell] == vid ||
              cell_label_[ncell] != FOLIAGE_DROPPED) {
            continue;
          }

          const float nx = px_[ncell], ny = py_[ncell], nz = pz_[ncell];
          const float dx = nx - cx, dy = ny - cy, dz = nz - cz;
          if (dx * dx + dy * dy + dz * dz > step_lim2) continue;

          const float vx = nx - axis_p.x();
          const float vy = ny - axis_p.y();
          const float vz = nz - axis_p.z();
          const float proj = vx * axis_u.x() + vy * axis_u.y() + vz * axis_u.z();
          const float px_perp = vx - proj * axis_u.x();
          const float py_perp = vy - proj * axis_u.y();
          const float pz_perp = vz - proj * axis_u.z();
          const float perp2 = px_perp * px_perp + py_perp * py_perp + pz_perp * pz_perp;

          if (perp2 > r_max2) {
            visit_stamp_[ncell] = vid;
            if (nz <= low_stem_z_lim) {
              ++radial_rejects_low;
            }
            continue;
          }

          visit_stamp_[ncell] = vid;
          bfs_queue_.push_back(ncell);
          region_cells_.push_back(ncell);
          acc.add(nx, ny, nz);

          if (acc.count == 15 || acc.count == 40) {
            auto pf = acc.solve();
            if (pf.valid && std::fabs(pf.axis.z()) >= cfg_.trunk_min_uz) {
              axis_p = pf.mean;
              axis_u = (pf.axis.z() >= 0.0f) ? pf.axis : -pf.axis;
            }
          }
        }
      }

      for (int32_t cidx : region_cells_) {
        cell_tried_[cidx] = 1;
      }

      if (static_cast<int>(region_cells_.size()) < cfg_.trunk_min_pts) continue;

      // Isolation guard: reject vertical cylinders cookie-cuttered out of a bush/hedge/canopy!
      const int low_cnt = static_cast<int>(region_cells_.size());
      const float isolation = static_cast<float>(low_cnt) /
                              static_cast<float>(low_cnt + 2 * radial_rejects_low);
      if (isolation < cfg_.trunk_min_isolation) continue;

      float z_min = std::numeric_limits<float>::max();
      float z_max = -std::numeric_limits<float>::max();
      for (int32_t cidx : region_cells_) {
        z_min = std::min(z_min, pz_[cidx]);
        z_max = std::max(z_max, pz_[cidx]);
      }
      if (z_max - z_min < cfg_.trunk_min_height) continue;

      constexpr int kMaxSlices = 48;
      float s_xmin[kMaxSlices], s_xmax[kMaxSlices], s_ymin[kMaxSlices], s_ymax[kMaxSlices];
      int s_cnt[kMaxSlices] = {};
      for (int s = 0; s < kMaxSlices; ++s) {
        s_xmin[s] = s_ymin[s] = std::numeric_limits<float>::max();
        s_xmax[s] = s_ymax[s] = -std::numeric_limits<float>::max();
      }
      const float inv_sh = 1.0f / std::max(0.1f, cfg_.trunk_flare_slice_h);
      for (int32_t cidx : region_cells_) {
        int s = std::clamp(static_cast<int>((pz_[cidx] - z_min) * inv_sh), 0, kMaxSlices - 1);
        ++s_cnt[s];
        s_xmin[s] = std::min(s_xmin[s], px_[cidx]);
        s_xmax[s] = std::max(s_xmax[s], px_[cidx]);
        s_ymin[s] = std::min(s_ymin[s], py_[cidx]);
        s_ymax[s] = std::max(s_ymax[s], py_[cidx]);
      }

      float z_cut = z_max + 0.01f;
      const int start_check_slice = static_cast<int>(0.9f * inv_sh);
      for (int s = start_check_slice; s < kMaxSlices; ++s) {
        if (s_cnt[s] == 0) continue;
        const float span = std::max(s_xmax[s] - s_xmin[s], s_ymax[s] - s_ymin[s]);
        if (span > cfg_.trunk_flare_max_span) {
          z_cut = z_min + static_cast<float>(s) * cfg_.trunk_flare_slice_h;
          break;
        }
      }

      CovAccum final_acc;
      final_acc.reset(sx0, sy0, sz0);
      float f_zmin = std::numeric_limits<float>::max();
      float f_zmax = -std::numeric_limits<float>::max();
      for (int32_t cidx : region_cells_) {
        if (pz_[cidx] > z_cut) continue;
        final_acc.add(px_[cidx], py_[cidx], pz_[cidx]);
        f_zmin = std::min(f_zmin, pz_[cidx]);
        f_zmax = std::max(f_zmax, pz_[cidx]);
      }

      if (final_acc.count < cfg_.trunk_min_pts) continue;
      if (f_zmax - f_zmin < cfg_.trunk_min_height) continue;
      if (f_zmin > est_ground_z_ + cfg_.trunk_seed_max_z_above_ground) continue;

      const auto tpf = final_acc.solve();
      if (!tpf.valid) continue;
      const float abs_uz = std::fabs(tpf.axis.z());
      const float sigma2 = std::sqrt(tpf.l2);
      const float sigma3 = std::sqrt(tpf.l3);
      const float lin = tpf.l1 / std::max(1e-4f, tpf.l2);

      if (abs_uz >= cfg_.trunk_min_uz &&
          sigma2 <= cfg_.trunk_max_sigma2 &&
          sigma3 <= cfg_.trunk_max_sigma3 &&
          lin >= cfg_.trunk_min_linearity) {
        for (int32_t cidx : region_cells_) {
          if (pz_[cidx] <= z_cut) {
            cell_label_[cidx] = FOLIAGE_TRUNK;
          }
        }
      }
    }
  }
}

void FoliageFilter::runLowObjectChannel() {
  const int rows = cfg_.rows;
  const int cols = cfg_.cols;
  const float max_z = est_ground_z_ + cfg_.low_obj_max_z_above_ground;
  const float anchor_max_z = est_ground_z_ + cfg_.low_obj_anchor_max_z_above_ground;
  const int max_scan_row = std::min(rows - 1, 65);

  std::memset(cell_tried_.data(), 0, cell_tried_.size());

  static constexpr int kDr[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
  static constexpr int kDc[8] = {-1, 0, 1, -1, 1, -1, 0, 1};

  for (int r0 = 0; r0 <= max_scan_row; ++r0) {
    const int base = r0 * cols;
    for (int c0 = 0; c0 < cols; ++c0) {
      const int seed_cell = base + c0;
      if (cell_pt_[seed_cell] < 0 || cell_label_[seed_cell] != FOLIAGE_DROPPED ||
          cell_tried_[seed_cell]) {
        continue;
      }
      if (pz_[seed_cell] > max_z) continue;

      ++cur_visit_id_;
      if (cur_visit_id_ == 0) {
        std::memset(visit_stamp_.data(), 0, visit_stamp_.size() * sizeof(uint32_t));
        cur_visit_id_ = 1;
      }
      const uint32_t vid = cur_visit_id_;

      bfs_queue_.clear();
      region_cells_.clear();

      visit_stamp_[seed_cell] = vid;
      bfs_queue_.push_back(seed_cell);
      region_cells_.push_back(seed_cell);

      float xmin = px_[seed_cell], xmax = px_[seed_cell];
      float ymin = py_[seed_cell], ymax = py_[seed_cell];
      float zmin = pz_[seed_cell], zmax = pz_[seed_cell];
      bool touches_low_plane = false;
      int smooth_links = 0;
      int rough_links = 0;

      size_t q_head = 0;
      while (q_head < bfs_queue_.size()) {
        const int cur = bfs_queue_[q_head++];
        const int cr = cur / cols;
        const int cc = cur - cr * cols;
        const int cs = col_step_[cr];
        const float cx = px_[cur], cy = py_[cur], cz = pz_[cur], cd = pr_[cur];

        const float step_lim = std::max(cfg_.low_obj_step_min, cfg_.low_obj_step_rel * cd);
        const float step_lim2 = step_lim * step_lim;
        const float smooth_lim = std::max(cfg_.low_obj_smooth_step_min, cfg_.low_obj_smooth_step_rel * cd);
        const float smooth_lim2 = smooth_lim * smooth_lim;
        const float rough_gate = std::max(cfg_.low_obj_rough_gate_min, cfg_.low_obj_rough_gate_rel * cd);
        const float rough_gate2 = rough_gate * rough_gate;

        for (int k = 0; k < 8; ++k) {
          const int nr = cr + kDr[k];
          if (nr < 0 || nr >= rows) continue;
          const int nc = wrap_col(cc + kDc[k] * cs, cols);
          const int ncell = nr * cols + nc;
          if (cell_pt_[ncell] < 0) continue;

          const float dx = px_[ncell] - cx;
          const float dy = py_[ncell] - cy;
          const float dz = pz_[ncell] - cz;
          const float d3_2 = dx * dx + dy * dy + dz * dz;

          if (k == 1 || k == 3 || k == 4 || k == 6) {
            if (d3_2 <= smooth_lim2) ++smooth_links;
            else if (d3_2 <= rough_gate2) ++rough_links;
          }

          if (cell_label_[ncell] == FOLIAGE_PLANE && pz_[ncell] <= max_z && d3_2 <= step_lim2) {
            touches_low_plane = true;
            continue;
          }
          if (cell_label_[ncell] != FOLIAGE_DROPPED || visit_stamp_[ncell] == vid) continue;
          if (pz_[ncell] > max_z || d3_2 > step_lim2) continue;

          visit_stamp_[ncell] = vid;
          bfs_queue_.push_back(ncell);
          region_cells_.push_back(ncell);

          xmin = std::min(xmin, px_[ncell]);
          xmax = std::max(xmax, px_[ncell]);
          ymin = std::min(ymin, py_[ncell]);
          ymax = std::max(ymax, py_[ncell]);
          zmin = std::min(zmin, pz_[ncell]);
          zmax = std::max(zmax, pz_[ncell]);
        }
      }

      for (int32_t cidx : region_cells_) {
        cell_tried_[cidx] = 1;
      }

      if (static_cast<int>(region_cells_.size()) < cfg_.low_obj_min_pts) continue;
      const float span = std::max({xmax - xmin, ymax - ymin, zmax - zmin});
      if (span < cfg_.low_obj_min_span) continue;

      const bool anchored = (zmin <= anchor_max_z) || touches_low_plane;
      if (!anchored) continue;

      const int total_links = smooth_links + rough_links;
      const float smooth_ratio = (total_links > 0)
                                     ? static_cast<float>(smooth_links) / static_cast<float>(total_links)
                                     : 0.0f;
      const float req_smooth = touches_low_plane ? (cfg_.low_obj_min_smooth_ratio * 0.80f)
                                                 : cfg_.low_obj_min_smooth_ratio;
      if (smooth_ratio >= req_smooth) {
        for (int32_t cidx : region_cells_) {
          cell_label_[cidx] = FOLIAGE_LOW_OBJ;
        }
      }
    }
  }
}

FoliageFilterStats FoliageFilter::filter(const std::vector<FoliagePoint> &pts,
                                         std::vector<uint8_t> &out_labels) {
  using Clock = std::chrono::steady_clock;
  const auto t0 = Clock::now();

  ensureWorkspace();
  FoliageFilterStats stats;
  stats.input_points = pts.size();

  out_labels.assign(pts.size(), FOLIAGE_DROPPED);
  if (pts.empty()) return stats;

  std::fill(cell_pt_.begin(), cell_pt_.end(), -1);
  std::memset(cell_label_.data(), FOLIAGE_DROPPED, cell_label_.size());
  pt_cell_.assign(pts.size(), -1);
  pt_range_.assign(pts.size(), 0.0f);

  const int rows = cfg_.rows;
  const int cols = cfg_.cols;
  const float inv_2pi = static_cast<float>(cols) / (2.0f * kPi);
  const float min_r2 = cfg_.min_range * cfg_.min_range;
  const float max_r2 = cfg_.max_range * cfg_.max_range;

  size_t valid_cnt = 0;
  for (size_t i = 0; i < pts.size(); ++i) {
    const float x = pts[i].x, y = pts[i].y, z = pts[i].z;
    const float r2 = x * x + y * y + z * z;
    if (!(r2 >= min_r2 && r2 <= max_r2)) continue;
    const int row = static_cast<int>(pts[i].ring);
    if (row < 0 || row >= rows) continue;

    ++valid_cnt;
    const float az = fast_atan2f(y, x) + kPi;
    int col = static_cast<int>(az * inv_2pi);
    if (col >= cols) col -= cols;
    else if (col < 0) col += cols;

    const int cell = row * cols + col;
    const float r = std::sqrt(r2);
    pt_cell_[i] = cell;
    pt_range_[i] = r;

    if (cell_pt_[cell] < 0 || r < pr_[cell]) {
      pr_[cell] = r;
      px_[cell] = x;
      py_[cell] = y;
      pz_[cell] = z;
      cell_pt_[cell] = static_cast<int32_t>(i);
    }
  }
  stats.valid_points = valid_cnt;
  const auto t_proj = Clock::now();
  stats.ms_proj = std::chrono::duration<double, std::milli>(t_proj - t0).count();

  if (cfg_.enable_ground) runGroundChannel();
  const auto t_gnd = Clock::now();
  stats.ms_ground = std::chrono::duration<double, std::milli>(t_gnd - t_proj).count();

  if (cfg_.enable_planes) runPlaneChannel();
  const auto t_pln = Clock::now();
  stats.ms_plane = std::chrono::duration<double, std::milli>(t_pln - t_gnd).count();

  if (cfg_.enable_trunks) runTrunkChannel();
  const auto t_trk = Clock::now();
  stats.ms_trunk = std::chrono::duration<double, std::milli>(t_trk - t_pln).count();

  if (cfg_.enable_low_objects) runLowObjectChannel();
  const auto t_obj = Clock::now();
  stats.ms_low_obj = std::chrono::duration<double, std::milli>(t_obj - t_trk).count();

  stats.ground_z = est_ground_z_;

  for (size_t i = 0; i < pts.size(); ++i) {
    const int cell = pt_cell_[i];
    if (cell < 0) continue;
    const uint8_t lbl = cell_label_[cell];
    if (lbl == FOLIAGE_DROPPED) continue;
    const float dup_tol = std::max(0.08f, 0.01f * pr_[cell]);
    if (std::fabs(pt_range_[i] - pr_[cell]) > dup_tol) continue;

    out_labels[i] = lbl;
    ++stats.kept_total;
    if (lbl == FOLIAGE_GROUND) ++stats.kept_ground;
    else if (lbl == FOLIAGE_PLANE) ++stats.kept_plane;
    else if (lbl == FOLIAGE_TRUNK) ++stats.kept_trunk;
    else if (lbl == FOLIAGE_LOW_OBJ) ++stats.kept_low_obj;
  }

  stats.elapsed_ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
  return stats;
}

}  // namespace fast_livo
