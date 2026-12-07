#include "plane_grow_filter.h"

#include <Eigen/Dense>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>

namespace fast_livo {

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kPi2 = 1.57079632679489661923f;

enum CellLbl : uint8_t {
  kDrop = 0,
  kPlane = 1,
  kGround = 2,
  kLowSmooth = 3
};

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

inline int wrap_col(int c, int cols) noexcept {
  if (c < 0) return c + cols;
  if (c >= cols) return c - cols;
  return c;
}

inline float fast_atan2_accurate(float y, float x) noexcept {
  const float ax = std::fabs(x);
  const float ay = std::fabs(y);
  const float mx = (ax > ay) ? ax : ay;
  if (mx < 1e-12f) return 0.0f;
  const float mn = (ax > ay) ? ay : ax;
  const float a = mn / mx;
  const float s = a * a;
  float r = a * (0.9998660f + s * (-0.3302995f + s * (0.1801410f + s * (-0.0851330f + s * 0.0208351f))));
  if (ay > ax) r = kPi2 - r;
  if (x < 0.0f) r = kPi - r;
  return (y < 0.0f) ? -r : r;
}

inline void sym3x3_minmax_eigvals(float c00, float c01, float c02,
                                  float c11, float c12, float c22,
                                  float &lmin_out, float &lmax_out) noexcept {
  const float q = (c00 + c11 + c22) * (1.0f / 3.0f);
  const float d00 = c00 - q, d11 = c11 - q, d22 = c22 - q;
  const float p1 = c01 * c01 + c02 * c02 + c12 * c12;
  const float p2 = d00 * d00 + d11 * d11 + d22 * d22 + 2.0f * p1;
  if (p2 <= 1e-20f) {
    const float v = (q > 0.0f) ? q : 0.0f;
    lmin_out = v; lmax_out = v;
    return;
  }
  const float p = std::sqrt(p2 * (1.0f / 6.0f));
  const float inv_p = 1.0f / p;
  const float b00 = d00 * inv_p, b11 = d11 * inv_p, b22 = d22 * inv_p;
  const float b01 = c01 * inv_p, b02 = c02 * inv_p, b12 = c12 * inv_p;
  const float det_b = b00 * (b11 * b22 - b12 * b12)
                    - b01 * (b01 * b22 - b12 * b02)
                    + b02 * (b01 * b12 - b11 * b02);
  float r = 0.5f * det_b;
  if (r < -1.0f) r = -1.0f;
  else if (r > 1.0f) r = 1.0f;
  const float phi = std::acos(r) * (1.0f / 3.0f);
  const float e_max = q + 2.0f * p * std::cos(phi);
  const float e_min = q + 2.0f * p * std::cos(phi + (2.0f * kPi / 3.0f));
  lmin_out = (e_min > 0.0f) ? e_min : 0.0f;
  lmax_out = (e_max > 0.0f) ? e_max : 0.0f;
}

struct SeedAccumF {
  int count = 0;
  float ox = 0.0f, oy = 0.0f, oz = 0.0f;
  float sx = 0.0f, sy = 0.0f, sz = 0.0f;
  float sxx = 0.0f, sxy = 0.0f, sxz = 0.0f, syy = 0.0f, syz = 0.0f, szz = 0.0f;

  inline void init(float origin_x, float origin_y, float origin_z) noexcept {
    count = 0;
    ox = origin_x; oy = origin_y; oz = origin_z;
    sx = sy = sz = 0.0f;
    sxx = sxy = sxz = syy = syz = szz = 0.0f;
  }

  inline void add(float x, float y, float z) noexcept {
    const float dx = x - ox, dy = y - oy, dz = z - oz;
    ++count;
    sx += dx; sy += dy; sz += dz;
    sxx += dx * dx; sxy += dx * dy; sxz += dx * dz;
    syy += dy * dy; syz += dy * dz; szz += dz * dz;
  }

  inline bool fitSeedIfFlat(float max_l3, float max_scat,
                            float &mx_out, float &my_out, float &mz_out,
                            float &nx_out, float &ny_out, float &nz_out,
                            float &l3_out) const noexcept {
    const float inv_n = 1.0f / static_cast<float>(count);
    const float mx = sx * inv_n, my = sy * inv_n, mz = sz * inv_n;
    const float c00 = sxx * inv_n - mx * mx;
    const float c01 = sxy * inv_n - mx * my;
    const float c02 = sxz * inv_n - mx * mz;
    const float c11 = syy * inv_n - my * my;
    const float c12 = syz * inv_n - my * mz;
    const float c22 = szz * inv_n - mz * mz;

    float l3 = 0.0f, l1 = 0.0f;
    sym3x3_minmax_eigvals(c00, c01, c02, c11, c12, c22, l3, l1);
    const float l1_safe = (l1 > 1e-12f) ? l1 : 1e-12f;
    if (l3 >= max_l3 || l3 >= max_scat * l1_safe) return false;

    const float a00 = c00 - l3, a11 = c11 - l3, a22 = c22 - l3;
    const float r01x = c01 * c12 - c02 * a11, r01y = c02 * c01 - a00 * c12, r01z = a00 * a11 - c01 * c01;
    const float n01 = r01x * r01x + r01y * r01y + r01z * r01z;
    const float r02x = c01 * a22 - c02 * c12, r02y = c02 * c02 - a00 * a22, r02z = a00 * c12 - c01 * c02;
    const float n02 = r02x * r02x + r02y * r02y + r02z * r02z;
    const float r12x = a11 * a22 - c12 * c12, r12y = c12 * c02 - c01 * a22, r12z = c01 * c12 - a11 * c02;
    const float n12 = r12x * r12x + r12y * r12y + r12z * r12z;

    float vx, vy, vz, vn;
    if (n01 >= n02 && n01 >= n12) { vx = r01x; vy = r01y; vz = r01z; vn = n01; }
    else if (n02 >= n12) { vx = r02x; vy = r02y; vz = r02z; vn = n02; }
    else { vx = r12x; vy = r12y; vz = r12z; vn = n12; }

    if (vn > 1e-18f) {
      const float inv_vn = 1.0f / std::sqrt(vn);
      nx_out = vx * inv_vn; ny_out = vy * inv_vn; nz_out = vz * inv_vn;
    } else {
      Eigen::Matrix3f cov;
      cov << c00, c01, c02, c01, c11, c12, c02, c12, c22;
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> es;
      es.computeDirect(cov, Eigen::ComputeEigenvectors);
      const Eigen::Vector3f n = es.eigenvectors().col(0);
      nx_out = n.x(); ny_out = n.y(); nz_out = n.z();
    }
    mx_out = ox + mx; my_out = oy + my; mz_out = oz + mz;
    l3_out = l3;
    return true;
  }
};

struct PlaneAccum {
  int count = 0;
  double ox = 0.0, oy = 0.0, oz = 0.0;
  double sx = 0.0, sy = 0.0, sz = 0.0;
  double sxx = 0.0, sxy = 0.0, sxz = 0.0, syy = 0.0, syz = 0.0, szz = 0.0;

  inline void add(float x, float y, float z) noexcept {
    if (count == 0) { ox = x; oy = y; oz = z; }
    ++count;
    const double dx = static_cast<double>(x) - ox;
    const double dy = static_cast<double>(y) - oy;
    const double dz = static_cast<double>(z) - oz;
    sx += dx; sy += dy; sz += dz;
    sxx += dx * dx; sxy += dx * dy; sxz += dx * dz;
    syy += dy * dy; syz += dy * dz; szz += dz * dz;
  }

  inline bool fit(float &mx_out, float &my_out, float &mz_out,
                  float &nx_out, float &ny_out, float &nz_out) const noexcept {
    if (count < 5) return false;
    const double inv_n = 1.0 / static_cast<double>(count);
    const double mx = sx * inv_n, my = sy * inv_n, mz = sz * inv_n;
    Eigen::Matrix3d cov;
    cov(0, 0) = sxx * inv_n - mx * mx;
    cov(0, 1) = cov(1, 0) = sxy * inv_n - mx * my;
    cov(0, 2) = cov(2, 0) = sxz * inv_n - mx * mz;
    cov(1, 1) = syy * inv_n - my * my;
    cov(1, 2) = cov(2, 1) = syz * inv_n - my * mz;
    cov(2, 2) = szz * inv_n - mz * mz;

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es;
    es.computeDirect(cov, Eigen::ComputeEigenvectors);
    const Eigen::Vector3d n = es.eigenvectors().col(0);
    mx_out = static_cast<float>(ox + mx);
    my_out = static_cast<float>(oy + my);
    mz_out = static_cast<float>(oz + mz);
    nx_out = static_cast<float>(n.x());
    ny_out = static_cast<float>(n.y());
    nz_out = static_cast<float>(n.z());
    return true;
  }
};

}  // namespace

PlaneGrowFilter::PlaneGrowFilter(const PlaneGrowFilterConfig &cfg) : cfg_(cfg) {
  ensureWorkspace();
}

void PlaneGrowFilter::setConfig(const PlaneGrowFilterConfig &cfg) {
  cfg_ = cfg;
  ensureWorkspace();
}

int32_t PlaneGrowFilter::nextStamp() noexcept {
  if (++cur_stamp_ == std::numeric_limits<int32_t>::max()) {
    std::memset(visit_stamp_.data(), 0, visit_stamp_.size() * sizeof(int32_t));
    cur_stamp_ = 1;
  }
  return cur_stamp_;
}

void PlaneGrowFilter::ensureWorkspace() {
  const int new_grid = cfg_.rows * cfg_.cols;
  if (new_grid != grid_size_) {
    grid_size_ = new_grid;
    range_img_.resize(grid_size_);
    px_.resize(grid_size_);
    py_.resize(grid_size_);
    pz_.resize(grid_size_);
    grid_to_pt_.resize(grid_size_);
    owner_.resize(grid_size_);
    seed_tried_.resize(grid_size_);
    visit_stamp_.assign(grid_size_, 0);
    cur_stamp_ = 0;

    cell_lbl_.resize(grid_size_);
    done_buf_.resize(grid_size_);
    nx_img_.resize(grid_size_);
    ny_img_.resize(grid_size_);
    nz_img_.resize(grid_size_);
    norm_valid_.resize(grid_size_);

    seeds_.reserve(16384);
    queue_.reserve(32768);
    comp_cells_.reserve(32768);
    pln_nx_.reserve(512);
    pln_ny_.reserve(512);
    pln_nz_.reserve(512);
  }
  const int gnd_sz = (std::min(cfg_.rows - 1, cfg_.gnd_max_ring) + 1) * cfg_.cols;
  if (static_cast<int>(rxy_img_.size()) < gnd_sz) {
    rxy_img_.resize(gnd_sz);
    gnd_tmp_.resize(gnd_sz);
  }
  col_step_.resize(cfg_.rows, 1);
  solid_angle_.resize(cfg_.rows, 1e-4f);
  constexpr float kDeg2Rad = kPi / 180.0f;
  const float dh_rad = (360.0f / static_cast<float>(cfg_.cols)) * kDeg2Rad;
  auto elev_at = [&](int r) -> float {
    if (cfg_.rows == 128) return kJt128ElevDeg[r];
    return -5.0f + 94.0f * static_cast<float>(r) / std::max(1, cfg_.rows - 1);
  };
  for (int r = 0; r < cfg_.rows; ++r) {
    float dv_up = (r + 1 < cfg_.rows) ? std::fabs(elev_at(r + 1) - elev_at(r)) : 0.7f;
    float dv_dn = (r > 0) ? std::fabs(elev_at(r) - elev_at(r - 1)) : dv_up;
    if (dv_up < 0.2f || dv_up > 5.0f) dv_up = 0.7f;
    if (dv_dn < 0.2f || dv_dn > 5.0f) dv_dn = 0.7f;

    const float elev_rad = elev_at(r) * kDeg2Rad;
    const float cos_e = std::max(0.02f, std::cos(elev_rad));
    const int st = (cos_e > 0.25f) ? static_cast<int>(std::lround(1.0f / cos_e)) : 4;
    col_step_[r] = std::clamp(st, 1, 4);

    const float eff_dh = std::max(0.0005f, dh_rad * cos_e);
    const float dphi_cell = 0.5f * (dv_up + dv_dn) * kDeg2Rad;
    solid_angle_[r] = eff_dh * dphi_cell;
  }
}

void PlaneGrowFilter::runRadialSlopeGround() {
  const int rows = cfg_.rows;
  const int cols = cfg_.cols;
  const int max_r = std::min(rows - 1, cfg_.gnd_max_ring);
  const float max_slope = cfg_.gnd_max_slope;

  std::memset(gnd_tmp_.data(), 0, static_cast<size_t>((max_r + 1) * cols));

  for (int c = 0; c < cols; ++c) {
    int prev_r = -1;
    float prev_rxy = 0.0f, prev_z = 0.0f;

    for (int r = 0; r <= std::min(5, max_r); ++r) {
      const int cell = r * cols + c;
      if (grid_to_pt_[cell] < 0) continue;
      const float z = pz_[cell];
      const float d = range_img_[cell];
      if (z > 0.45f || z < -1.5f) continue;

      int h_ok = 0;
      const int rbase = r * cols;
      for (int dc = -2; dc <= 2; ++dc) {
        if (dc == 0) continue;
        const int nc = rbase + wrap_col(c + dc, cols);
        if (grid_to_pt_[nc] < 0) continue;
        if (std::fabs(pz_[nc] - z) <= 0.09f &&
            std::fabs(range_img_[nc] - d) <= std::max(0.35f, 0.06f * d)) {
          ++h_ok;
        }
      }
      if (h_ok >= 2) {
        gnd_tmp_[cell] = 1;
        prev_r = r;
        prev_rxy = rxy_img_[cell];
        prev_z = z;
        break;
      }
    }
    if (prev_r < 0) continue;

    for (int r = prev_r + 1; r <= max_r; ++r) {
      const int cell = r * cols + c;
      if (grid_to_pt_[cell] < 0) continue;
      const float cur_rxy = rxy_img_[cell];
      const float cur_z = pz_[cell];
      const float dr = cur_rxy - prev_rxy;
      const float dz = cur_z - prev_z;

      if (dr <= 0.08f) {
        if (dz > 0.12f) break;
        continue;
      }
      if (std::fabs(dz) <= max_slope * dr && std::fabs(dz) <= 0.70f) {
        const int cl = r * cols + wrap_col(c - 1, cols);
        const int cr = r * cols + wrap_col(c + 1, cols);
        const float r_lim = std::max(0.45f, 0.08f * range_img_[cell]);
        bool h_ok = (owner_[cell] > 0 && std::fabs(pln_nz_[owner_[cell]]) > 0.85f);
        if (!h_ok && grid_to_pt_[cl] >= 0 &&
            std::fabs(pz_[cl] - cur_z) <= 0.10f && std::fabs(range_img_[cl] - range_img_[cell]) <= r_lim) {
          h_ok = true;
        }
        if (!h_ok && grid_to_pt_[cr] >= 0 &&
            std::fabs(pz_[cr] - cur_z) <= 0.10f && std::fabs(range_img_[cr] - range_img_[cell]) <= r_lim) {
          h_ok = true;
        }
        if (h_ok) {
          gnd_tmp_[cell] = 1;
          prev_r = r;
          prev_rxy = cur_rxy;
          prev_z = cur_z;
        } else {
          break;
        }
      } else {
        break;
      }
    }
  }

  for (int r = 0; r <= max_r; ++r) {
    const int rb = r * cols;
    for (int c = 0; c < cols; ++c) {
      const int cell = rb + c;
      if (!gnd_tmp_[cell]) continue;
      int cnt = 0;
      for (int dc = -2; dc <= 2; ++dc) {
        if (gnd_tmp_[rb + wrap_col(c + dc, cols)]) ++cnt;
      }
      if (cnt >= 3 && cell_lbl_[cell] == kDrop) {
        cell_lbl_[cell] = kGround;
      }
    }
  }
}

void PlaneGrowFilter::runScheme2Low(int max_low_row, double &prep_ms, double &grow_ms) {
  using Clock = std::chrono::steady_clock;
  const auto t0 = Clock::now();

  const int rows = cfg_.rows;
  const int cols = cfg_.cols;
  const int max_row = std::min({rows - 1, 72, max_low_row});
  if (max_row < 0) {
    prep_ms = grow_ms = 0.0;
    return;
  }
  const size_t low_cells = static_cast<size_t>((max_row + 1) * cols);
  std::memset(norm_valid_.data(), 0, low_cells);

  const float z_lim = cfg_.z_keep_below;
  const float quad_cos = cfg_.s2_quad_cos;
  const int32_t *__restrict g2p = grid_to_pt_.data();
  const float *__restrict px = px_.data();
  const float *__restrict py = py_.data();
  const float *__restrict pz = pz_.data();
  const float *__restrict rng = range_img_.data();
  const uint8_t *__restrict lbl = cell_lbl_.data();
  const int32_t *__restrict own = owner_.data();
  const float *__restrict pnx = pln_nx_.data();
  const float *__restrict pny = pln_ny_.data();
  const float *__restrict pnz = pln_nz_.data();
  float *__restrict nxi = nx_img_.data();
  float *__restrict nyi = ny_img_.data();
  float *__restrict nzi = nz_img_.data();
  uint8_t *__restrict nval = norm_valid_.data();

  for (int r = 0; r <= max_row; ++r) {
    const int rb = r * cols;
    const int rb_dn = (r > 0) ? ((r - 1) * cols) : -1;
    const int rb_up = (r + 1 < rows) ? ((r + 1) * cols) : -1;

    for (int c = 0; c < cols; ++c) {
      const int cell = rb + c;
      if (g2p[cell] < 0) continue;
      const float cz = pz[cell];
      if (cz > z_lim) continue;

      const uint8_t cl = lbl[cell];
      if (cl == kPlane) {
        const int pid = own[cell];
        float nx = pnx[pid], ny = pny[pid], nz = pnz[pid];
        if (nx * px[cell] + ny * py[cell] + nz * cz > 0.0f) {
          nx = -nx; ny = -ny; nz = -nz;
        }
        nxi[cell] = nx; nyi[cell] = ny; nzi[cell] = nz;
        nval[cell] = 2;
        continue;
      }
      if (cl == kGround) continue;

      const float cx = px[cell], cy = py[cell], cd = rng[cell];
      const float sh = (0.035f * cd > 0.24f) ? (0.035f * cd) : 0.24f;
      const float sv = (0.048f * cd > 0.30f) ? (0.048f * cd) : 0.30f;
      const float sh2 = sh * sh, sv2 = sv * sv;

      const int cL = rb + ((c > 0) ? (c - 1) : (cols - 1));
      const int cR = rb + ((c + 1 < cols) ? (c + 1) : 0);

      float vLx = 0, vLy = 0, vLz = 0, vRx = 0, vRy = 0, vRz = 0;
      bool okL = false, okR = false;
      if (g2p[cL] >= 0) {
        vLx = px[cL] - cx; vLy = py[cL] - cy; vLz = pz[cL] - cz;
        const float l2 = vLx * vLx + vLy * vLy + vLz * vLz;
        okL = (l2 > 1e-6f && l2 <= sh2);
      }
      if (g2p[cR] >= 0) {
        vRx = px[cR] - cx; vRy = py[cR] - cy; vRz = pz[cR] - cz;
        const float l2 = vRx * vRx + vRy * vRy + vRz * vRz;
        okR = (l2 > 1e-6f && l2 <= sh2);
      }
      if (!okL && !okR) continue;

      float vDx = 0, vDy = 0, vDz = 0, vUx = 0, vUy = 0, vUz = 0;
      bool okD = false, okU = false;
      if (rb_dn >= 0) {
        const int cD = rb_dn + c;
        if (g2p[cD] >= 0) {
          vDx = px[cD] - cx; vDy = py[cD] - cy; vDz = pz[cD] - cz;
          const float l2 = vDx * vDx + vDy * vDy + vDz * vDz;
          okD = (l2 > 1e-6f && l2 <= sv2);
        }
      }
      if (rb_up >= 0) {
        const int cU = rb_up + c;
        if (g2p[cU] >= 0) {
          vUx = px[cU] - cx; vUy = py[cU] - cy; vUz = pz[cU] - cz;
          const float l2 = vUx * vUx + vUy * vUy + vUz * vUz;
          okU = (l2 > 1e-6f && l2 <= sv2);
        }
      }
      if (!okD && !okU) continue;

      float qx[4], qy[4], qz[4];
      int nq = 0;
      auto add_q = [&](float ax, float ay, float az, float bx, float by, float bz) noexcept {
        float nx = ay * bz - az * by;
        float ny = az * bx - ax * bz;
        float nz = ax * by - ay * bx;
        const float nl2 = nx * nx + ny * ny + nz * nz;
        if (nl2 < 1e-10f) return;
        const float inv_nl = 1.0f / std::sqrt(nl2);
        nx *= inv_nl; ny *= inv_nl; nz *= inv_nl;
        if (nx * cx + ny * cy + nz * cz > 0.0f) {
          nx = -nx; ny = -ny; nz = -nz;
        }
        qx[nq] = nx; qy[nq] = ny; qz[nq] = nz;
        ++nq;
      };
      if (okR && okU) add_q(vRx, vRy, vRz, vUx, vUy, vUz);
      if (okL && okU) add_q(-vLx, -vLy, -vLz, vUx, vUy, vUz);
      if (okR && okD) add_q(vRx, vRy, vRz, -vDx, -vDy, -vDz);
      if (okL && okD) add_q(-vLx, -vLy, -vLz, -vDx, -vDy, -vDz);
      if (nq < 2) continue;

      float ax = 0.0f, ay = 0.0f, az = 0.0f;
      for (int i = 0; i < nq; ++i) { ax += qx[i]; ay += qy[i]; az += qz[i]; }
      const float nl2 = ax * ax + ay * ay + az * az;
      if (nl2 < 1e-10f) continue;
      const float inv_nl = 1.0f / std::sqrt(nl2);
      ax *= inv_nl; ay *= inv_nl; az *= inv_nl;

      int good_q = 0;
      for (int i = 0; i < nq; ++i) {
        if (qx[i] * ax + qy[i] * ay + qz[i] * az >= quad_cos) ++good_q;
      }
      if (good_q >= ((nq > 2) ? (nq - 1) : 2)) {
        nxi[cell] = ax; nyi[cell] = ay; nzi[cell] = az;
        nval[cell] = 1;
      }
    }
  }
  const auto t1 = Clock::now();

  static constexpr int kDr8[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
  static constexpr int kDc8[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
  std::memset(done_buf_.data(), 0, low_cells);

  const float grow_cos = cfg_.s2_grow_cos;
  uint8_t *__restrict done = done_buf_.data();
  int32_t *__restrict vstamp = visit_stamp_.data();
  uint8_t *__restrict lbl_mut = cell_lbl_.data();
  const float *__restrict sa = solid_angle_.data();

  for (int r0 = 0; r0 <= max_row; ++r0) {
    const int rb = r0 * cols;
    for (int c0 = 0; c0 < cols; ++c0) {
      const int start = rb + c0;
      if (done[start] || nval[start] != 1) continue;

      const int32_t st = nextStamp();
      queue_.clear();
      comp_cells_.clear();
      queue_.push_back({start, static_cast<int16_t>(r0), static_cast<int16_t>(c0)});
      vstamp[start] = st;
      done[start] = 1;

      float area_sum = 0.0f;
      int new_pts = 0, je1_pts = 0, rough_adj = 0;
      float zmin = pz[start], zmax = pz[start];
      float xmin = px[start], xmax = px[start], ymin = py[start], ymax = py[start];
      size_t head = 0;

      while (head < queue_.size()) {
        const QueueCell qc = queue_[head++];
        const int cur = qc.cell;
        const int cr = qc.r;
        const int cc = qc.c;
        const float cx = px[cur], cy = py[cur], cz = pz[cur], cd = rng[cur];
        const float cnx = nxi[cur], cny = nyi[cur], cnz = nzi[cur];

        ++new_pts;
        comp_cells_.push_back(cur);
        area_sum += cd * cd * sa[cr];
        if (cz < zmin) zmin = cz;
        if (cz > zmax) zmax = cz;
        if (cx < xmin) xmin = cx;
        if (cx > xmax) xmax = cx;
        if (cy < ymin) ymin = cy;
        if (cy > ymax) ymax = cy;

        const float step_lim = (0.032f * cd > 0.24f) ? (0.032f * cd) : 0.24f;
        const float step_lim2 = step_lim * step_lim;
        const float rough_lim = (0.06f * cd > 0.45f) ? (0.06f * cd) : 0.45f;
        const float rough_lim2 = rough_lim * rough_lim;
        const bool inner_col = (cc > 0 && cc + 1 < cols);

        for (int k = 0; k < 8; ++k) {
          const int nr = cr + kDr8[k];
          if (nr < 0 || nr > max_row) continue;
          const int nc = inner_col ? (cc + kDc8[k]) : wrap_col(cc + kDc8[k], cols);
          const int ncell = nr * cols + nc;
          if (g2p[ncell] < 0 || vstamp[ncell] == st) continue;
          if (lbl_mut[ncell] == kGround) continue;

          const float dx = px[ncell] - cx, dy = py[ncell] - cy, dz = pz[ncell] - cz;
          const float d3_2 = dx * dx + dy * dy + dz * dz;

          const uint8_t nv = nval[ncell];
          if (nv == 0) {
            if (d3_2 <= rough_lim2) {
              vstamp[ncell] = st;
              ++rough_adj;
            }
            continue;
          }
          if (d3_2 > step_lim2) continue;

          if (cnx * nxi[ncell] + cny * nyi[ncell] + cnz * nzi[ncell] < grow_cos) {
            if (d3_2 <= rough_lim2) {
              vstamp[ncell] = st;
              ++rough_adj;
            }
            continue;
          }

          if (done[ncell] && nv != 2) continue;
          vstamp[ncell] = st;
          if (nv == 2) {
            ++je1_pts;
            const float nd = rng[ncell];
            area_sum += nd * nd * sa[nr];
          } else {
            done[ncell] = 1;
            queue_.push_back({ncell, static_cast<int16_t>(nr), static_cast<int16_t>(nc)});
          }
        }
      }

      const float coh = static_cast<float>(new_pts) / static_cast<float>(new_pts + rough_adj);
      const float dz_span = zmax - zmin;
      const float xy_span = std::max(xmax - xmin, ymax - ymin);
      const bool big_surface = (new_pts >= cfg_.s2_min_pts && area_sum >= cfg_.s2_min_area && coh >= 0.45f);
      const bool attached_to_je1 = (je1_pts >= 3 && new_pts >= 8 && coh >= 0.40f);
      const bool trunk_like = (new_pts >= cfg_.s2_trunk_min_pts && dz_span >= cfg_.s2_trunk_min_dz &&
                               xy_span <= 0.65f && coh >= 0.50f);
      if (big_surface || attached_to_je1 || trunk_like) {
        for (int cell : comp_cells_) {
          if (lbl_mut[cell] == kDrop) lbl_mut[cell] = kLowSmooth;
        }
      }
    }
  }
  const auto t2 = Clock::now();
  prep_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
  grow_ms = std::chrono::duration<double, std::milli>(t2 - t1).count();
}

PlaneGrowFilterStats PlaneGrowFilter::filter(const std::vector<PlaneGrowPoint> &pts,
                                             std::vector<uint8_t> &out_keep) {
  using Clock = std::chrono::steady_clock;
  const auto t0 = Clock::now();
  ensureWorkspace();

  PlaneGrowFilterStats st;
  st.input_points = pts.size();
  out_keep.assign(pts.size(), 0);
  if (pts.empty()) return st;

  const int rows = cfg_.rows;
  const int cols = cfg_.cols;
  const float min_r2 = cfg_.min_range * cfg_.min_range;
  const float max_r2 = cfg_.max_range * cfg_.max_range;
  const float inv_2pi = static_cast<float>(cols) / (2.0f * kPi);
  const int gnd_max_ring = cfg_.gnd_max_ring;
  const float z_low_lim = cfg_.z_keep_below;

  std::memset(grid_to_pt_.data(), 0xFF, grid_to_pt_.size() * sizeof(int32_t));
  std::memset(owner_.data(), 0, owner_.size() * sizeof(int32_t));
  std::memset(seed_tried_.data(), 0, seed_tried_.size());
  std::memset(cell_lbl_.data(), kDrop, cell_lbl_.size());
  pt_to_cell_.resize(pts.size());
  pln_nx_.assign(1, 0.0f);
  pln_ny_.assign(1, 0.0f);
  pln_nz_.assign(1, 1.0f);

  // Stage 1: Hastings atan2 projection; compute rxy sqrt ONLY for ground rings <= gnd_max_ring.
  size_t valid_cnt = 0;
  int max_low_row = -1;
  int32_t *__restrict g2p = grid_to_pt_.data();
  int32_t *__restrict p2c = pt_to_cell_.data();
  float *__restrict rng = range_img_.data();
  float *__restrict rxy = rxy_img_.data();
  float *__restrict px = px_.data();
  float *__restrict py = py_.data();
  float *__restrict pz = pz_.data();

  const size_t n_pts = pts.size();
  for (size_t i = 0; i < n_pts; ++i) {
    const float x = pts[i].x, y = pts[i].y, z = pts[i].z;
    const float rxy2 = x * x + y * y;
    const float r2 = rxy2 + z * z;
    if (!(r2 >= min_r2 && r2 <= max_r2)) {
      p2c[i] = -1;
      continue;
    }
    const int row = static_cast<int>(pts[i].ring);
    if (row < 0 || row >= rows) {
      p2c[i] = -1;
      continue;
    }
    ++valid_cnt;
    const float az = fast_atan2_accurate(y, x) + kPi;
    int col = static_cast<int>(az * inv_2pi);
    if (col >= cols) col -= cols;
    else if (col < 0) col += cols;
    const int cell = row * cols + col;
    const float r = std::sqrt(r2);
    if (g2p[cell] < 0 || r < rng[cell]) {
      rng[cell] = r;
      if (row <= gnd_max_ring) rxy[cell] = std::sqrt(rxy2);
      px[cell] = x;
      py[cell] = y;
      pz[cell] = z;
      g2p[cell] = static_cast<int32_t>(i);
      if (z <= z_low_lim && row > max_low_row) max_low_row = row;
    }
    p2c[i] = cell;
  }
  st.valid_points = valid_cnt;
  const auto t1 = Clock::now();

  // Stage 2: Sparse seed scan + center-shifted float32 5x5 PCA + eigenvalues-first fast reject!
  seeds_.clear();
  const int s_stride = std::max(1, cfg_.seed_stride);
  const float seed_max_scat = cfg_.seed_max_scat;
  const float seed_max_sigma = cfg_.seed_max_sigma;
  const float tol_rel_35 = 0.35f * cfg_.tol_rel;

  for (int r0 = 1; r0 < rows - 1; r0 += s_stride) {
    const int cstep = col_step_[r0];
    const int c_stride = s_stride * cstep;
    const int r_lo = std::max(0, r0 - 2);
    const int r_hi = std::min(rows - 1, r0 + 2);
    const bool check_gnd = (r0 <= 6);
    const int margin = 2 * cstep;

    for (int c0 = 0; c0 < cols; c0 += c_stride) {
      const int center = r0 * cols + c0;
      if (g2p[center] < 0) continue;

      const float d0 = rng[center];
      const float x0 = px[center], y0 = py[center], z0 = pz[center];
      const float d_gate = (0.14f * d0 > 0.45f) ? (0.14f * d0) : 0.45f;
      const bool inner = (c0 >= margin && c0 < cols - margin);

      SeedAccumF acc;
      acc.init(x0, y0, z0);

      if (inner) {
        if (!check_gnd) {
          for (int nr = r_lo; nr <= r_hi; ++nr) {
            const int rb = nr * cols + c0;
            for (int k = -2; k <= 2; ++k) {
              const int ncell = rb + k * cstep;
              if (g2p[ncell] >= 0 && std::fabs(rng[ncell] - d0) <= d_gate) {
                acc.add(px[ncell], py[ncell], pz[ncell]);
              }
            }
          }
        } else {
          for (int nr = r_lo; nr <= r_hi; ++nr) {
            const int rb = nr * cols + c0;
            for (int k = -2; k <= 2; ++k) {
              const int ncell = rb + k * cstep;
              if (g2p[ncell] >= 0 &&
                  (std::fabs(rng[ncell] - d0) <= d_gate || std::fabs(pz[ncell] - z0) <= 0.12f)) {
                acc.add(px[ncell], py[ncell], pz[ncell]);
              }
            }
          }
        }
      } else {
        for (int nr = r_lo; nr <= r_hi; ++nr) {
          const int rb = nr * cols;
          for (int k = -2; k <= 2; ++k) {
            const int ncell = rb + wrap_col(c0 + k * cstep, cols);
            if (g2p[ncell] < 0) continue;
            if (std::fabs(rng[ncell] - d0) <= d_gate ||
                (check_gnd && std::fabs(pz[ncell] - z0) <= 0.12f)) {
              acc.add(px[ncell], py[ncell], pz[ncell]);
            }
          }
        }
      }

      if (acc.count < 8) continue;
      const float eff_sig = (tol_rel_35 * d0 > seed_max_sigma) ? (tol_rel_35 * d0) : seed_max_sigma;
      float mx, my, mz, nx, ny, nz, l3;
      if (acc.fitSeedIfFlat(eff_sig * eff_sig, seed_max_scat, mx, my, mz, nx, ny, nz, l3)) {
        seeds_.push_back(SeedCand{center, static_cast<int16_t>(r0), static_cast<int16_t>(c0),
                                  l3, mx, my, mz, nx, ny, nz});
      }
    }
  }
  std::sort(seeds_.begin(), seeds_.end(),
            [](const SeedCand &a, const SeedCand &b) { return a.l3 < b.l3; });
  const auto t2 = Clock::now();

  // Stage 3: Iterative BFS plane region growing (division-free queue + unrolled jump_empty)
  static constexpr int kDr4[4] = {0, 0, -1, 1};
  static constexpr int kDc4[4] = {-1, 1, 0, 0};
  static constexpr int kDr8[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
  static constexpr int kDc8[8] = {-1, 0, 1, -1, 1, -1, 0, 1};

  int32_t *__restrict own = owner_.data();
  uint8_t *__restrict tried = seed_tried_.data();
  int32_t *__restrict vstamp = visit_stamp_.data();
  uint8_t *__restrict lbl = cell_lbl_.data();
  const float *__restrict sa = solid_angle_.data();
  const int *__restrict csteps = col_step_.data();
  const float tol_min = cfg_.tol_min;
  const float tol_rel = cfg_.tol_rel;
  const bool jump_empty = cfg_.jump_empty;

  int32_t next_plane_id = 1;
  for (const SeedCand &sc : seeds_) {
    if (own[sc.cell] != 0 || tried[sc.cell]) continue;
    const int32_t stmp = nextStamp();

    float mx = sc.mx, my = sc.my, mz = sc.mz;
    float pnx = sc.nx, pny = sc.ny, pnz = sc.nz;
    bool is_horiz = std::fabs(pnz) > 0.85f;
    PlaneAccum acc;
    queue_.clear();
    queue_.push_back({sc.cell, sc.r, sc.c});
    vstamp[sc.cell] = stmp;
    acc.add(px[sc.cell], py[sc.cell], pz[sc.cell]);

    float area_sum = 0.0f;
    bool locked = false;
    size_t head = 0;

    if (jump_empty) {
      while (head < queue_.size()) {
        const QueueCell qc = queue_[head++];
        const int c = qc.cell;
        const int r0 = qc.r;
        const int col0 = qc.c;
        const float cx = px[c], cy = py[c], cz = pz[c];
        const float dc = rng[c];
        area_sum += dc * dc * sa[r0];

        const float max_step = is_horiz
            ? std::min(20.0f, std::max(1.2f, 0.70f * dc))
            : std::min(2.2f, std::max(0.55f, 0.15f * dc));
        const float max_step2 = max_step * max_step;
        const int cs = csteps[r0];
        const bool inner_col = (col0 >= 2 * cs && col0 < cols - 2 * cs);

        for (int d = 0; d < 8; ++d) {
          const int dr = kDr8[d];
          const int dc_step = kDc8[d] * cs;

          int nr = r0 + dr;
          if (nr < 0 || nr >= rows) continue;
          int nc = inner_col ? (col0 + dc_step) : wrap_col(col0 + dc_step, cols);
          int ncell = nr * cols + nc;

          if (g2p[ncell] < 0) {
            nr += dr;
            if (nr < 0 || nr >= rows) continue;
            nc = inner_col ? (nc + dc_step) : wrap_col(col0 + 2 * dc_step, cols);
            ncell = nr * cols + nc;
            if (g2p[ncell] < 0) continue;
          }

          if (vstamp[ncell] == stmp || own[ncell] != 0) continue;

          const float nx = px[ncell], ny = py[ncell], nz = pz[ncell];
          const float dx = nx - cx, dy = ny - cy, dz = nz - cz;
          if (dx * dx + dy * dy + dz * dz > max_step2) continue;

          const float dn = rng[ncell];
          const float tol = (tol_rel * dn > tol_min) ? (tol_rel * dn) : tol_min;
          const float pdist = std::fabs((nx - mx) * pnx + (ny - my) * pny + (nz - mz) * pnz);
          if (pdist > tol) continue;

          vstamp[ncell] = stmp;
          queue_.push_back({ncell, static_cast<int16_t>(nr), static_cast<int16_t>(nc)});
          if (!locked) {
            acc.add(nx, ny, nz);
            if (acc.count == 20 || acc.count == 80 || acc.count == 200) {
              float nmx, nmy, nmz, nnx, nny, nnz;
              if (acc.fit(nmx, nmy, nmz, nnx, nny, nnz)) {
                if (std::fabs(nnx * pnx + nny * pny + nnz * pnz) > 0.90f) {
                  mx = nmx; my = nmy; mz = nmz;
                  pnx = nnx; pny = nny; pnz = nnz;
                  is_horiz = std::fabs(pnz) > 0.85f;
                }
              }
              if (acc.count == 200) locked = true;
            }
          }
        }
      }
    } else {
      while (head < queue_.size()) {
        const QueueCell qc = queue_[head++];
        const int c = qc.cell;
        const int r0 = qc.r;
        const int col0 = qc.c;
        const float cx = px[c], cy = py[c], cz = pz[c];
        const float dc = rng[c];
        area_sum += dc * dc * sa[r0];

        const float max_step = is_horiz
            ? std::min(20.0f, std::max(1.2f, 0.70f * dc))
            : std::min(2.2f, std::max(0.55f, 0.15f * dc));
        const float max_step2 = max_step * max_step;

        for (int d = 0; d < 4; ++d) {
          const int nr = r0 + kDr4[d];
          if (nr < 0 || nr >= rows) continue;
          const int nc = wrap_col(col0 + kDc4[d], cols);
          const int ncell = nr * cols + nc;
          if (g2p[ncell] < 0 || vstamp[ncell] == stmp || own[ncell] != 0) continue;

          const float nx = px[ncell], ny = py[ncell], nz = pz[ncell];
          const float dx = nx - cx, dy = ny - cy, dz = nz - cz;
          if (dx * dx + dy * dy + dz * dz > max_step2) continue;

          const float dn = rng[ncell];
          const float tol = (tol_rel * dn > tol_min) ? (tol_rel * dn) : tol_min;
          const float pdist = std::fabs((nx - mx) * pnx + (ny - my) * pny + (nz - mz) * pnz);
          if (pdist > tol) continue;

          vstamp[ncell] = stmp;
          queue_.push_back({ncell, static_cast<int16_t>(nr), static_cast<int16_t>(nc)});
          if (!locked) {
            acc.add(nx, ny, nz);
            if (acc.count == 20 || acc.count == 80 || acc.count == 200) {
              float nmx, nmy, nmz, nnx, nny, nnz;
              if (acc.fit(nmx, nmy, nmz, nnx, nny, nnz)) {
                if (std::fabs(nnx * pnx + nny * pny + nnz * pnz) > 0.90f) {
                  mx = nmx; my = nmy; mz = nmz;
                  pnx = nnx; pny = nny; pnz = nnz;
                  is_horiz = std::fabs(pnz) > 0.85f;
                }
              }
              if (acc.count == 200) locked = true;
            }
          }
        }
      }
    }

    const bool accept = (static_cast<int>(queue_.size()) >= cfg_.min_plane_pts) &&
                        (area_sum >= cfg_.min_area_m2);
    if (accept) {
      const int32_t pid = next_plane_id++;
      pln_nx_.push_back(pnx);
      pln_ny_.push_back(pny);
      pln_nz_.push_back(pnz);
      for (const QueueCell &qc : queue_) {
        own[qc.cell] = pid;
        tried[qc.cell] = 1;
        lbl[qc.cell] = kPlane;
      }
    } else {
      for (const QueueCell &qc : queue_) {
        tried[qc.cell] = 1;
      }
    }
  }
  const auto t3 = Clock::now();

  double gnd_ms = 0.0, lp_ms = 0.0, lg_ms = 0.0;
  if (cfg_.low_zone_mode == 2) {
    runRadialSlopeGround();
    const auto t4 = Clock::now();
    gnd_ms = std::chrono::duration<double, std::milli>(t4 - t3).count();
    runScheme2Low(max_low_row, lp_ms, lg_ms);

    uint8_t *__restrict ok = out_keep.data();
    for (size_t i = 0; i < n_pts; ++i) {
      const int cell = p2c[i];
      if (cell < 0) continue;
      const uint8_t cl = lbl[cell];
      if (cl != kDrop) {
        ok[i] = 1;
        ++st.kept_total;
        if (cl == kPlane) ++st.kept_plane;
        else if (cl == kGround) ++st.kept_ground;
        else ++st.kept_low_extra;
      }
    }
  } else {
    uint8_t *__restrict ok = out_keep.data();
    for (size_t i = 0; i < n_pts; ++i) {
      const int cell = p2c[i];
      if (cell < 0) continue;
      const bool is_plane = (own[cell] > 0);
      const bool is_low_z = (pts[i].z <= z_low_lim);
      if (is_plane || is_low_z) {
        ok[i] = 1;
        ++st.kept_total;
        if (is_plane) ++st.kept_plane;
        else ++st.kept_low_extra;
      }
    }
  }

  st.num_seeds = static_cast<int>(seeds_.size());
  st.num_planes = next_plane_id - 1;
  st.ms_proj = std::chrono::duration<double, std::milli>(t1 - t0).count();
  st.ms_seed = std::chrono::duration<double, std::milli>(t2 - t1).count();
  st.ms_grow = std::chrono::duration<double, std::milli>(t3 - t2).count();
  st.ms_gnd = gnd_ms;
  st.ms_low_prep = lp_ms;
  st.ms_low_grow = lg_ms;
  st.elapsed_ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
  return st;
}

}  // namespace fast_livo
