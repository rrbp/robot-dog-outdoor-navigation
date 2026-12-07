// Decode the benchmark recorder's PCAP with official angle, optical and firing corrections.
#include "hesai_lidar_sdk.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <thread>
#include <vector>

using namespace hesai::lidar;

#pragma pack(push, 1)
struct OutputPoint {
  float x, y, z, intensity;
  double timestamp;  // Unix UTC seconds, including the per-laser firing offset.
  uint16_t ring;
};
#pragma pack(pop)

int main(int, char** argv) {
  // Positional inputs are supplied by tests/convert_recording.py: PCAP, angles,
  // firetime CSV, output directory, exclusive UTC cutoff in nanoseconds.
  const std::filesystem::path output(argv[4]);
  const uint64_t cutoff_ns = std::stoull(argv[5]);
  std::filesystem::create_directories(output);
  std::ofstream index(output / "scans.csv");
  index.exceptions(std::ios::badbit | std::ios::failbit);
  index << "frame_index,start_utc_ns,end_utc_ns,point_count,path,complete_scan\n";
  std::atomic<bool> complete{false};
  std::atomic<int64_t> last_callback{std::chrono::steady_clock::now().time_since_epoch().count()};

  // timeSecond/timeNanosecond contain firing offsets; the SDK's ordinary
  // timestamp member is packet time in UDP1.4 and must not be used here.
  HesaiLidarSdk<LidarPointXYZICRTT> sdk;
  DriverParam param;
  param.input_param.source_type = DATA_FROM_PCAP;
  param.input_param.pcap_path = argv[1];
  param.input_param.correction_file_path = argv[2];
  param.input_param.firetimes_path = argv[3];
  param.input_param.use_ptc_connected = false;
  param.decoder_param.pcap_play_synchronization = false;
  param.decoder_param.pcap_play_in_loop = false;
  param.decoder_param.distance_correction_flag = true;
  param.decoder_param.use_timestamp_type = point_cloud_timestamp;
  param.log_path = (output / "sdk.log").string();
  sdk.Init(param);
  const auto emit_frame = [&](const LidarDecodedFrame<LidarPointXYZICRTT>& frame) {
    last_callback = std::chrono::steady_clock::now().time_since_epoch().count();
    if (complete) return;  // Stop after the requested saved-data interval.
    uint64_t start_ns = std::numeric_limits<uint64_t>::max(), end_ns = 0;
    std::vector<OutputPoint> points;
    points.reserve(frame.points_num);
    for (uint32_t i = 0; i < frame.points_num; ++i) {
      const auto& p = frame.points[i];
      // This recording explicitly stores TAI calendar time; TAI-UTC = 37 s.
      const uint64_t utc_ns = (p.timeSecond - 37) * 1000000000ULL + p.timeNanosecond;
      start_ns = std::min(start_ns, utc_ns);
      end_ns = std::max(end_ns, utc_ns);
      points.push_back({p.x, p.y, p.z, float(p.intensity),
                        double(p.timeSecond - 37) + double(p.timeNanosecond) * 1e-9, p.ring});
    }
    if (start_ns >= cutoff_ns) { complete = true; return; }
    const auto filename = std::to_string(frame.frame_index) + ".bin";
    std::ofstream scan(output / filename, std::ios::binary);
    scan.exceptions(std::ios::badbit | std::ios::failbit);
    scan.write(reinterpret_cast<const char*>(points.data()), points.size() * sizeof(OutputPoint));
    index << frame.frame_index << ',' << start_ns << ',' << end_ns << ','
          << points.size() << ',' << filename << ',' << (frame.scan_complete && frame.frame_index != 0) << '\n';
  };
  sdk.RegRecvCallback(std::function<void(const LidarDecodedFrame<LidarPointXYZICRTT>&)>(emit_frame));
  sdk.Start();
  std::cout << "lidar_type=" << sdk.lidar_ptr_->GetLidarType()
            << " angle_loaded=" << *sdk.lidar_ptr_->GetGeneralParser()->getCorrectionLoadFlag()
            << " firetime_loaded=" << *sdk.lidar_ptr_->GetGeneralParser()->getFiretimeLoadFlag()
            << " optical_correction=" << param.decoder_param.distance_correction_flag << std::endl;
  while (!complete) {
    // The reader can reach EOF before queued packets have produced their frame.
    const auto last = std::chrono::steady_clock::time_point(
        std::chrono::steady_clock::duration(last_callback.load()));
    if (sdk.lidar_ptr_->IsPlayEnded() && std::chrono::steady_clock::now() - last > std::chrono::seconds(1)) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  sdk.Stop();
  // At PCAP EOF there is no next azimuth crossing to publish the trailing
  // partial revolution. Finish pending SDK work and retain those real returns.
  auto& tail = sdk.lidar_ptr_->frame_;
  if (!complete && tail.packet_num > 0) {
    while (!sdk.lidar_ptr_->ComputeXYZIComplete(tail.packet_num))
      std::this_thread::sleep_for(std::chrono::microseconds(100));
    sdk.lidar_ptr_->GetGeneralParser()->FrameProcess(tail);
    tail.points_num = 0;
    for (uint32_t packet = 0; packet < tail.packet_num; ++packet) {
      std::memmove(tail.points + tail.points_num, tail.points + packet * tail.per_points_num,
                   tail.valid_points[packet] * sizeof(LidarPointXYZICRTT));
      tail.points_num += tail.valid_points[packet];
    }
    emit_frame(tail);
  }
}
