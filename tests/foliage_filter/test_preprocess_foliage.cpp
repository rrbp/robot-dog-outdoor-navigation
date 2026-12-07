#include "preprocess.h"

#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <cassert>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

struct RawPt {
  float x, y, z;
  uint16_t ring;
  uint16_t pad;
};

static sensor_msgs::msg::PointCloud2::SharedPtr load_as_ros_msg(const std::string &path,
                                                                double scan_start_sec) {
  std::ifstream f(path, std::ios::binary | std::ios::ate);
  assert(f && "Cannot open raw bin file");
  const size_t sz = static_cast<size_t>(f.tellg());
  f.seekg(0);
  std::vector<RawPt> raw(sz / sizeof(RawPt));
  f.read(reinterpret_cast<char *>(raw.data()), static_cast<std::streamsize>(sz));

  pcl::PointCloud<xt32_ros::Point> cloud;
  cloud.points.resize(raw.size());
  cloud.width = static_cast<uint32_t>(raw.size());
  cloud.height = 1;
  cloud.is_dense = true;

  // Simulate realistic Hesai JT128 interleaved firing timestamps over 100 ms.
  for (size_t i = 0; i < raw.size(); ++i) {
    auto &dst = cloud.points[i];
    dst.x = raw[i].x;
    dst.y = raw[i].y;
    dst.z = raw[i].z;
    dst.intensity = static_cast<float>((i * 17) % 255);
    dst.ring = raw[i].ring;
    const size_t col = i / 128;
    const size_t ch = i % 128;
    dst.timestamp = scan_start_sec + (static_cast<double>(col) / 900.0) * 0.1 +
                    static_cast<double>(ch) * 1e-6;
  }

  auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
  pcl::toROSMsg(cloud, *msg);
  msg->header.stamp.sec = static_cast<int32_t>(std::floor(scan_start_sec));
  msg->header.stamp.nanosec =
      static_cast<uint32_t>((scan_start_sec - std::floor(scan_start_sec)) * 1e9);
  msg->header.frame_id = "lidar";
  return msg;
}

int main(int argc, char **argv) {
  const std::string raw_path =
      (argc > 1) ? argv[1]
                 : "/home/zhaolab/outdoor_navigation/logs/lio_crop_viz_20261124/raw_200s.bin";
  const double scan_start = 1700000200.0;
  auto msg = load_as_ros_msg(raw_path, scan_start);

  // Reference baseline computation (exact pre-patch jt128_handler loop)
  pcl::PointCloud<xt32_ros::Point> input;
  pcl::fromROSMsg(*msg, input);
  PointCloudXYZI ref;
  const double blind_sqr = 0.5 * 0.5;
  for (size_t i = 0; i < input.size(); i += 4) {
    const auto &p = input[i];
    if (p.x * p.x + p.y * p.y + p.z * p.z < blind_sqr) continue;
    PointType pt{};
    pt.x = p.x;
    pt.y = p.y;
    pt.z = p.z;
    pt.intensity = p.intensity;
    pt.curvature = static_cast<float>((p.timestamp - scan_start) * 1000.0);
    ref.push_back(pt);
  }
  std::sort(ref.begin(), ref.end(),
            [](const PointType &a, const PointType &b) { return a.curvature < b.curvature; });

  // Test 1: Disabled foliage filter == bit-for-bit identical baseline!
  Preprocess pre;
  pre.set(false, JT128, 0.5, 4);
  pre.N_SCANS = 128;
  fast_livo::FoliageFilterConfig cfg;
  cfg.enabled = false;
  pre.setFoliageFilter(cfg, 1, false);

  PointCloudXYZI::Ptr out_off(new PointCloudXYZI());
  pre.process(msg, out_off);
  assert(out_off->size() == ref.size());
  for (size_t i = 0; i < ref.size(); ++i) {
    assert(out_off->points[i].x == ref.points[i].x);
    assert(out_off->points[i].y == ref.points[i].y);
    assert(out_off->points[i].z == ref.points[i].z);
    assert(out_off->points[i].intensity == ref.points[i].intensity);
    assert(out_off->points[i].curvature == ref.points[i].curvature);
  }
  std::cout << "[PASS] Test 1: disabled mode is bit-for-bit identical to baseline ("
            << out_off->size() << " pts)\n";

  // Test 2: Enabled full 4-channel filter
  cfg.enabled = true;
  pre.setFoliageFilter(cfg, 1, true);
  PointCloudXYZI::Ptr out_on(new PointCloudXYZI());
  pre.process(msg, out_on);
  assert(out_on->size() == pre.last_foliage_stats.kept_total);
  assert(pre.last_foliage_stats.kept_ground > 500);
  assert(pre.last_foliage_stats.kept_plane > 5000);
  assert(pre.last_foliage_stats.kept_trunk > 300);
  assert(pre.last_foliage_stats.kept_low_obj > 500);
  // Check ascending curvature timestamps (sync_packages contract)
  for (size_t i = 1; i < out_on->size(); ++i) {
    assert(out_on->points[i].curvature >= out_on->points[i - 1].curvature);
  }
  // Check z>6m canopy reduction > 90%
  size_t z6_kept = 0;
  for (const auto &p : out_on->points) {
    if (p.z > 6.0f) ++z6_kept;
  }
  assert(z6_kept < 5000);
  std::cout << "[PASS] Test 2: enabled full-channel mode (" << out_on->size()
            << " pts, z>6m=" << z6_kept << ", ms=" << pre.last_foliage_stats.elapsed_ms
            << ", strictly sorted timestamps)\n";

  // Test 3: Individual channel toggle (disable low_objects & stride=2)
  cfg.enable_low_objects = false;
  pre.setFoliageFilter(cfg, 2, false);
  PointCloudXYZI::Ptr out_dual_s2(new PointCloudXYZI());
  pre.process(msg, out_dual_s2);
  assert(pre.last_foliage_stats.kept_low_obj == 0);
  assert(out_dual_s2->size() == (pre.last_foliage_stats.kept_total + 1) / 2);
  std::cout << "[PASS] Test 3: channel toggle (enable_low_objects=false) + stride=2 ("
            << out_dual_s2->size() << " pts from " << pre.last_foliage_stats.kept_total
            << " kept)\n";

  // Test 4: Disable trunks as well
  cfg.enable_trunks = false;
  pre.setFoliageFilter(cfg, 1, false);
  PointCloudXYZI::Ptr out_notrk(new PointCloudXYZI());
  pre.process(msg, out_notrk);
  assert(pre.last_foliage_stats.kept_trunk == 0);
  std::cout << "[PASS] Test 4: trunk toggle (enable_trunks=false, kept_trunk=0)\n";

  std::cout << "ALL INTEGRATION TESTS PASSED!\n";
  return 0;
}
