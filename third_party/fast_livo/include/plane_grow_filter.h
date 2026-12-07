#ifndef FAST_LIVO_PLANE_GROW_FILTER_H_
#define FAST_LIVO_PLANE_GROW_FILTER_H_

#include <cstdint>
#include <vector>

namespace fast_livo {

struct PlaneGrowPoint {
  float x;
  float y;
  float z;
  uint16_t ring;
};

struct PlaneGrowFilterConfig {
  bool enabled = false;
  int rows = 128;
  int cols = 900;
  float min_range = 0.5f;
  float max_range = 100.0f;

  // Pass-1 je1 parameters (0.6%*r, minA=1.00 m^2, minPts=20, 8-nbr jump 1 empty cell)
  int seed_stride = 3;
  float seed_max_scat = 0.008f;
  float seed_max_sigma = 0.010f;
  float tol_min = 0.0f;
  float tol_rel = 0.006f;
  float min_area_m2 = 1.00f;
  int min_plane_pts = 20;
  bool jump_empty = true;

  // Low-zone handling below z_keep_below (m):
  //   0 = keep all valid points with z <= z_keep_below (passthrough)
  //   2 = GroundSlope (radial-slope ground) + Scheme 2 (cross-product quadrant normals + smooth-normal BFS)
  int low_zone_mode = 0;
  float z_keep_below = 2.0f;

  // Radial-slope ground parameters (used when low_zone_mode == 2)
  int gnd_max_ring = 10;
  float gnd_max_slope = 0.22f;

  // Scheme 2 (cross-product normal continuity) parameters (used when low_zone_mode == 2)
  float s2_quad_cos = 0.82f;
  float s2_grow_cos = 0.90f;
  float s2_min_area = 0.15f;
  int s2_min_pts = 12;
  float s2_trunk_min_dz = 0.65f;
  int s2_trunk_min_pts = 12;
};

struct PlaneGrowFilterStats {
  size_t input_points = 0;
  size_t valid_points = 0;
  size_t kept_total = 0;
  size_t kept_plane = 0;
  size_t kept_ground = 0;
  size_t kept_low_extra = 0;
  int num_seeds = 0;
  int num_planes = 0;
  double ms_proj = 0.0;
  double ms_seed = 0.0;
  double ms_grow = 0.0;
  double ms_gnd = 0.0;
  double ms_low_prep = 0.0;
  double ms_low_grow = 0.0;
  double elapsed_ms = 0.0;
};

class PlaneGrowFilter {
 public:
  explicit PlaneGrowFilter(const PlaneGrowFilterConfig &cfg = PlaneGrowFilterConfig{});

  void setConfig(const PlaneGrowFilterConfig &cfg);
  const PlaneGrowFilterConfig &config() const { return cfg_; }

  PlaneGrowFilterStats filter(const std::vector<PlaneGrowPoint> &pts,
                              std::vector<uint8_t> &out_keep);

 private:
  struct SeedCand {
    int32_t cell;
    int16_t r;
    int16_t c;
    float l3;
    float mx, my, mz;
    float nx, ny, nz;
  };

  struct QueueCell {
    int32_t cell;
    int16_t r;
    int16_t c;
  };

  void ensureWorkspace();
  int32_t nextStamp() noexcept;
  void runRadialSlopeGround();
  void runScheme2Low(int max_low_row, double &prep_ms, double &grow_ms);

  PlaneGrowFilterConfig cfg_;
  int grid_size_ = 0;

  std::vector<float> range_img_, rxy_img_;
  std::vector<float> px_, py_, pz_;
  std::vector<int32_t> grid_to_pt_;
  std::vector<int32_t> pt_to_cell_;
  std::vector<int32_t> owner_;
  std::vector<float> pln_nx_, pln_ny_, pln_nz_;
  std::vector<uint8_t> seed_tried_;
  std::vector<int32_t> visit_stamp_;
  int32_t cur_stamp_ = 0;

  std::vector<uint8_t> cell_lbl_;
  std::vector<uint8_t> gnd_tmp_;
  std::vector<uint8_t> done_buf_;
  std::vector<float> nx_img_, ny_img_, nz_img_;
  std::vector<uint8_t> norm_valid_;

  std::vector<SeedCand> seeds_;
  std::vector<QueueCell> queue_;
  std::vector<int32_t> comp_cells_;
  std::vector<int> col_step_;
  std::vector<float> solid_angle_;
};

}  // namespace fast_livo

#endif  // FAST_LIVO_PLANE_GROW_FILTER_H_
