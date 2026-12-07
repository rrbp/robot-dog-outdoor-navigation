#include "foliage_filter.h"

#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <unordered_set>
#include <vector>

struct RawPt {
  float x, y, z;
  uint16_t ring;
  uint16_t pad;
};

static size_t count_voxels(const std::vector<fast_livo::FoliagePoint> &pts,
                           const std::vector<uint8_t> &labels, float leaf) {
  std::unordered_set<int64_t> vox;
  vox.reserve(pts.size() / 4 + 1024);
  const float inv = 1.0f / leaf;
  for (size_t i = 0; i < pts.size(); ++i) {
    if (!labels[i]) continue;
    const int64_t ix = static_cast<int64_t>(std::floor(pts[i].x * inv)) + 100000;
    const int64_t iy = static_cast<int64_t>(std::floor(pts[i].y * inv)) + 100000;
    const int64_t iz = static_cast<int64_t>(std::floor(pts[i].z * inv)) + 100000;
    vox.insert((ix << 40) ^ (iy << 20) ^ iz);
  }
  return vox.size();
}

static float simulate_adaptive_leaf(const std::vector<fast_livo::FoliagePoint> &pts,
                                    const std::vector<uint8_t> &labels) {
  for (float leaf = 0.10f; leaf <= 0.501f; leaf += 0.02f) {
    if (count_voxels(pts, labels, leaf) <= 6000) return leaf;
  }
  return 0.50f;
}

int main(int argc, char **argv) {
  if (argc < 3) {
    std::cerr << "Usage: bench_foliage_filter <raw_dir> <out_dir>\n";
    return 1;
  }
  const std::string raw_dir = argv[1];
  const std::string out_dir = argv[2];
  const std::vector<std::string> frames = {"60s", "120s", "200s", "280s", "360s", "500s", "620s"};

  struct Preset {
    std::string name;
    fast_livo::FoliageFilterConfig cfg;
  };

  std::vector<Preset> presets;
  {
    fast_livo::FoliageFilterConfig c;
    c.enabled = true;
    c.enable_low_objects = false;
    presets.push_back({"v2_dual", c});
  }
  {
    fast_livo::FoliageFilterConfig c;
    c.enabled = true;
    c.enable_low_objects = true;
    presets.push_back({"v2_full", c});
  }

  std::cout << std::fixed << std::setprecision(2);
  std::cout << "preset,frame,valid,kept,kept_pct,gnd,pln,trk,obj,z6_raw,z6_kept,z6_cut_pct,vg_leaf,ms_tot,ms_proj,ms_gnd,ms_pln,ms_trk,ms_obj\n";

  for (const auto &preset : presets) {
    fast_livo::FoliageFilter filter(preset.cfg);
    for (const auto &fr : frames) {
      const std::string path = raw_dir + "/raw_" + fr + ".bin";
      std::ifstream f(path, std::ios::binary | std::ios::ate);
      if (!f) continue;
      const size_t sz = static_cast<size_t>(f.tellg());
      f.seekg(0);
      std::vector<RawPt> raw(sz / sizeof(RawPt));
      f.read(reinterpret_cast<char *>(raw.data()), static_cast<std::streamsize>(sz));

      std::vector<fast_livo::FoliagePoint> pts(raw.size());
      for (size_t i = 0; i < raw.size(); ++i) {
        pts[i] = {raw[i].x, raw[i].y, raw[i].z, raw[i].ring};
      }

      std::vector<uint8_t> labels;
      filter.filter(pts, labels);
      double t_tot = 0, t_p = 0, t_g = 0, t_pl = 0, t_tr = 0, t_o = 0;
      fast_livo::FoliageFilterStats st;
      for (int r = 0; r < 5; ++r) {
        st = filter.filter(pts, labels);
        t_tot += st.elapsed_ms;
        t_p += st.ms_proj;
        t_g += st.ms_ground;
        t_pl += st.ms_plane;
        t_tr += st.ms_trunk;
        t_o += st.ms_low_obj;
      }

      size_t z6_raw = 0, z6_kept = 0;
      for (size_t i = 0; i < pts.size(); ++i) {
        const float r2 = pts[i].x * pts[i].x + pts[i].y * pts[i].y + pts[i].z * pts[i].z;
        if (r2 < 0.25f) continue;
        if (pts[i].z > 6.0f) {
          ++z6_raw;
          if (labels[i]) ++z6_kept;
        }
      }
      const double z6_cut = (z6_raw > 0) ? (100.0 * (1.0 - static_cast<double>(z6_kept) / z6_raw)) : 100.0;
      const double kept_pct = (st.valid_points > 0) ? (100.0 * st.kept_total / st.valid_points) : 0.0;
      const float vg_leaf = simulate_adaptive_leaf(pts, labels);

      std::cout << preset.name << "," << fr << "," << st.valid_points << "," << st.kept_total
                << "," << kept_pct << "," << st.kept_ground << "," << st.kept_plane
                << "," << st.kept_trunk << "," << st.kept_low_obj
                << "," << z6_raw << "," << z6_kept << "," << z6_cut
                << "," << vg_leaf << "," << t_tot / 5.0 << "," << t_p / 5.0 << "," << t_g / 5.0
                << "," << t_pl / 5.0 << "," << t_tr / 5.0 << "," << t_o / 5.0 << "\n";

      const std::string out_path = out_dir + "/lbl_" + fr + "_" + preset.name + ".bin";
      std::ofstream of(out_path, std::ios::binary);
      of.write(reinterpret_cast<const char *>(labels.data()), static_cast<std::streamsize>(labels.size()));
    }
  }
  return 0;
}
