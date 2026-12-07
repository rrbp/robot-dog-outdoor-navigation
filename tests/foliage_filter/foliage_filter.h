#ifndef FAST_LIVO_FOLIAGE_FILTER_H_
#define FAST_LIVO_FOLIAGE_FILTER_H_

#include <cstdint>
#include <vector>

namespace fast_livo {

enum FoliageLabel : uint8_t {
  FOLIAGE_DROPPED  = 0,
  FOLIAGE_GROUND   = 1,
  FOLIAGE_PLANE    = 2,
  FOLIAGE_TRUNK    = 3,
  FOLIAGE_LOW_OBJ  = 4
};

struct FoliagePoint {
  float x;
  float y;
  float z;
  uint16_t ring;
};

struct FoliageFilterConfig {
  // Master toggles & independent channel switches
  bool enabled = false;
  bool enable_ground = true;
  bool enable_planes = true;
  bool enable_trunks = true;
  bool enable_low_objects = true;

  // Sensor & range image geometry (JT128: 128 x 900)
  int rows = 128;
  int cols = 900;
  float min_range = 0.5f;
  float max_range = 100.0f;

  // Channel 0: Ground plane extraction
  int ground_max_row = 12;
  float ground_seed_z_min = -1.2f;
  float ground_seed_z_max = 0.35f;
  float ground_seed_max_r = 18.0f;
  float ground_min_nz = 0.90f;
  float ground_tol_min = 0.12f;
  float ground_tol_rel = 0.012f;

  // Channel 1: 2D Large Plane Region Growing (Locked Normal)
  int plane_seed_row_step = 3;
  int plane_seed_col_step = 4;
  int plane_seed_half_w = 2;          // 5x5 angular seed window
  int plane_seed_min_pts = 7;
  float plane_seed_sigma_min = 0.028f;
  float plane_seed_sigma_rel = 0.0025f;
  float plane_seed_max_scat = 0.007f;
  float plane_seed_min_l2_l1 = 0.025f;
  float plane_seed_depth_gate_rel = 0.14f;
  float plane_seed_inlier_ratio = 0.70f;

  float plane_grow_tol_min = 0.048f;
  float plane_grow_tol_rel = 0.0042f;
  float plane_grow_step_min = 0.65f;
  float plane_grow_step_rel = 0.12f;
  float plane_normal_lock_cos = 0.95f;
  int plane_lock_count = 180;

  // Regime A: vertical walls / fences (|nz| <= wall_max_nz)
  float wall_max_nz = 0.35f;
  float wall_min_area = 0.32f;
  float wall_min_len1 = 0.70f;
  float wall_min_len2 = 0.22f;
  float wall_max_rms_min = 0.045f;
  float wall_max_rms_rel = 0.0032f;
  float wall_min_cohesion = 0.45f;

  // High wall guard (z_mean > wall_high_z): rejects close vertical canopy sides
  // while keeping distant building walls peeking through tree gaps.
  float wall_high_z = 2.4f;
  float wall_high_near_r = 14.0f;
  float wall_high_near_min_area = 0.90f;
  float wall_high_near_min_len1 = 1.35f;
  float wall_high_far_min_area = 0.40f;
  float wall_high_min_cohesion = 0.60f;
  float wall_high_max_rms_min = 0.032f;

  // Regime B: low non-vertical planes (z_mean <= low_plane_max_z)
  float low_plane_max_z = 2.0f;
  float low_plane_min_area = 0.18f;
  float low_plane_min_len1 = 0.45f;
  float low_plane_max_rms_min = 0.045f;
  float low_plane_min_cohesion = 0.44f;

  // Regime C: high non-vertical planes (strict against canopy bottom skin!)
  float high_plane_min_area = 3.2f;
  float high_plane_min_len1 = 2.2f;
  float high_plane_min_len2 = 0.9f;
  float high_plane_max_rms_min = 0.028f;
  float high_plane_min_cohesion = 0.74f;

  // Channel 2: 1D Vertical Cylinder / Trunk & Pole Growing
  float trunk_seed_max_z_above_ground = 2.4f;
  float trunk_max_radius = 0.28f;
  float trunk_step_min = 0.38f;
  float trunk_step_rel = 0.055f;
  float trunk_min_height = 0.90f;
  float trunk_min_uz = 0.87f;
  float trunk_max_sigma2 = 0.14f;
  float trunk_max_sigma3 = 0.075f;
  float trunk_min_linearity = 6.0f;
  float trunk_min_isolation = 0.62f;   // rejects tubes cookie-cuttered inside bushes/canopies
  int trunk_min_pts = 12;
  float trunk_flare_slice_h = 0.30f;
  float trunk_flare_max_span = 0.52f;

  // Channel 3: Low-Zone Ground-Anchored Solid Object Rescue (Cars / E-Bikes)
  float low_obj_max_z_above_ground = 2.10f;
  float low_obj_anchor_max_z_above_ground = 0.60f;
  float low_obj_step_min = 0.22f;
  float low_obj_step_rel = 0.025f;
  float low_obj_smooth_step_min = 0.14f;
  float low_obj_smooth_step_rel = 0.020f;
  float low_obj_rough_gate_min = 0.75f;
  float low_obj_rough_gate_rel = 0.10f;
  float low_obj_min_smooth_ratio = 0.58f;
  int low_obj_min_pts = 8;
  float low_obj_min_span = 0.25f;
};

struct FoliageFilterStats {
  size_t input_points = 0;
  size_t valid_points = 0;
  size_t kept_total = 0;
  size_t kept_ground = 0;
  size_t kept_plane = 0;
  size_t kept_trunk = 0;
  size_t kept_low_obj = 0;
  float ground_z = -0.30f;
  double elapsed_ms = 0.0;
  double ms_proj = 0.0;
  double ms_ground = 0.0;
  double ms_plane = 0.0;
  double ms_trunk = 0.0;
  double ms_low_obj = 0.0;
};

class FoliageFilter {
 public:
  explicit FoliageFilter(const FoliageFilterConfig &cfg = FoliageFilterConfig{});

  void setConfig(const FoliageFilterConfig &cfg);
  const FoliageFilterConfig &config() const { return cfg_; }

  FoliageFilterStats filter(const std::vector<FoliagePoint> &pts,
                            std::vector<uint8_t> &out_labels);

 private:
  void ensureWorkspace();
  void runGroundChannel();
  void runPlaneChannel();
  void runTrunkChannel();
  void runLowObjectChannel();

  FoliageFilterConfig cfg_;
  int grid_size_ = 0;

  std::vector<float> px_, py_, pz_, pr_;
  std::vector<int32_t> cell_pt_;
  std::vector<uint8_t> cell_label_;
  std::vector<uint8_t> cell_tried_;
  std::vector<uint32_t> visit_stamp_;
  uint32_t cur_visit_id_ = 1;

  std::vector<int32_t> pt_cell_;
  std::vector<float> pt_range_;

  std::vector<int32_t> bfs_queue_;
  std::vector<int32_t> region_cells_;
  std::vector<int> col_step_;

  float est_ground_z_ = -0.30f;
  float ground_nx_ = 0.0f, ground_ny_ = 0.0f, ground_nz_ = 1.0f;
  float ground_mx_ = 0.0f, ground_my_ = 0.0f, ground_mz_ = -0.30f;
  bool has_ground_plane_ = false;
};

}  // namespace fast_livo

#endif  // FAST_LIVO_FOLIAGE_FILTER_H_
