#include "plane_grow_filter.h"

#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

struct RawPt {
  float x, y, z;
  uint16_t ring;
  uint16_t pad;
};

int main(int argc, char **argv) {
  const std::string raw_dir = (argc > 1) ? argv[1] : "/home/zhaolab/outdoor_navigation/logs/lio_crop_viz_20261124";
  const std::string out_dir = (argc > 2) ? argv[2] : "/home/zhaolab/outdoor_navigation/tests/perf_opt/out";
  const std::string tag = (argc > 3) ? argv[3] : "base";
  const std::vector<std::string> frames = {"60s", "120s", "200s", "280s", "360s", "500s", "620s"};

  fast_livo::PlaneGrowFilterConfig cfg;
  cfg.enabled = true;
  cfg.seed_stride = 3;
  cfg.tol_rel = 0.006f;
  cfg.min_area_m2 = 1.00f;
  cfg.min_plane_pts = 20;
  cfg.z_keep_below = 2.0f;
  cfg.jump_empty = true;
  cfg.low_zone_mode = 2;
  cfg.s2_quad_cos = 0.82f;
  cfg.s2_grow_cos = 0.90f;
  cfg.s2_min_area = 0.15f;
  cfg.s2_min_pts = 12;

  fast_livo::PlaneGrowFilter flt(cfg);
  std::cout << std::fixed << std::setprecision(2);
  std::cout << "tag,frame,kept,pln,gnd,low,tot,proj,seed,grow,gnd_ms,lp,lg\n";

  double s_tot = 0, s_proj = 0, s_seed = 0, s_grow = 0, s_gnd = 0, s_lp = 0, s_lg = 0;
  for (const auto &fr : frames) {
    std::ifstream f(raw_dir + "/raw_" + fr + ".bin", std::ios::binary | std::ios::ate);
    const size_t sz = static_cast<size_t>(f.tellg());
    f.seekg(0);
    std::vector<RawPt> raw(sz / sizeof(RawPt));
    f.read(reinterpret_cast<char *>(raw.data()), static_cast<std::streamsize>(sz));
    std::vector<fast_livo::PlaneGrowPoint> pts(raw.size());
    for (size_t i = 0; i < raw.size(); ++i) pts[i] = {raw[i].x, raw[i].y, raw[i].z, raw[i].ring};

    std::vector<uint8_t> keep;
    flt.filter(pts, keep);  // warmup
    double tot = 0, proj = 0, seed = 0, grow = 0, gnd = 0, lp = 0, lg = 0;
    fast_livo::PlaneGrowFilterStats st;
    constexpr int kReps = 10;
    for (int r = 0; r < kReps; ++r) {
      st = flt.filter(pts, keep);
      tot += st.elapsed_ms; proj += st.ms_proj; seed += st.ms_seed;
      grow += st.ms_grow; gnd += st.ms_gnd; lp += st.ms_low_prep; lg += st.ms_low_grow;
    }
    tot /= kReps; proj /= kReps; seed /= kReps; grow /= kReps; gnd /= kReps; lp /= kReps; lg /= kReps;
    s_tot += tot; s_proj += proj; s_seed += seed; s_grow += grow; s_gnd += gnd; s_lp += lp; s_lg += lg;
    std::cout << tag << "," << fr << "," << st.kept_total << "," << st.kept_plane << ","
              << st.kept_ground << "," << st.kept_low_extra << ","
              << tot << "," << proj << "," << seed << "," << grow << "," << gnd << "," << lp << "," << lg << "\n";

    std::ofstream of(out_dir + "/keep_" + fr + "_" + tag + ".bin", std::ios::binary);
    of.write(reinterpret_cast<const char *>(keep.data()), static_cast<std::streamsize>(keep.size()));
  }
  const int n = static_cast<int>(frames.size());
  std::cout << tag << ",MEAN,0,0,0,0,"
            << s_tot / n << "," << s_proj / n << "," << s_seed / n << "," << s_grow / n << ","
            << s_gnd / n << "," << s_lp / n << "," << s_lg / n << "\n";
  return 0;
}
