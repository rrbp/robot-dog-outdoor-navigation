// Thin offline adapter: use installed grid_map_pcl, with an explicit experiment YAML.
#include <chrono>
#include <fstream>
#include <iomanip>
#include <sys/resource.h>

#include <rclcpp/rclcpp.hpp>
#include <grid_map_pcl/GridMapPclLoader.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>

int main(int, char **argv)
{
  // Arguments: parameters.yaml input.pcd output_bag metrics.json.
  const auto started = std::chrono::steady_clock::now();
  rclcpp::init(0, nullptr);
  grid_map::GridMapPclLoader loader(rclcpp::get_logger("native_pcl_offline"));
  loader.loadParameters(argv[1]);
  loader.loadCloudFromPcdFile(argv[2]);
  const auto loaded = std::chrono::steady_clock::now();

  // Keep the native ordering: outlier filtering, voxel sampling, then XY-column clustering.
  loader.preProcessInputCloud();
  const auto preprocessed = std::chrono::steady_clock::now();
  loader.initializeGridMapGeometryFromInputCloud();
  loader.addLayerFromInputCloud("elevation");
  auto grid = loader.getGridMap();
  grid.setFrameId("map");
  const auto computed = std::chrono::steady_clock::now();
  const bool saved = grid_map::GridMapRosConverter::saveToBag(grid, argv[3], "/terrain/global");
  const auto finished = std::chrono::steady_clock::now();

  // This process's RSS is Linux KiB; finite heights are observations accepted by PCL, not free space.
  rusage usage{};
  getrusage(RUSAGE_SELF, &usage);
  const auto &height = grid.get("elevation");
  const auto size = grid.getSize();
  const auto length = grid.getLength();
  const auto position = grid.getPosition();
  const auto start_index = grid.getStartIndex();
  std::ofstream metrics(argv[4]);
  metrics << std::setprecision(17)
          << "{\n  \"frame\": \"map\",\n  \"layer\": \"elevation\",\n"
          << "  \"topic\": \"/terrain/global\",\n"
          << "  \"resolution_m\": " << grid.getResolution() << ",\n"
          << "  \"size_xy_cells\": [" << size.x() << ", " << size.y() << "],\n"
          << "  \"length_xy_m\": [" << length.x() << ", " << length.y() << "],\n"
          << "  \"center_xy_m\": [" << position.x() << ", " << position.y() << "],\n"
          << "  \"start_index\": [" << start_index.x() << ", " << start_index.y() << "],\n"
          << "  \"finite_height_cells\": " << height.array().isFinite().count() << ",\n"
          << "  \"total_cells\": " << height.size() << ",\n"
          << "  \"load_wall_seconds\": " << std::chrono::duration<double>(loaded - started).count() << ",\n"
          << "  \"preprocess_wall_seconds\": " << std::chrono::duration<double>(preprocessed - loaded).count() << ",\n"
          << "  \"grid_wall_seconds\": " << std::chrono::duration<double>(computed - preprocessed).count() << ",\n"
          << "  \"save_wall_seconds\": " << std::chrono::duration<double>(finished - computed).count() << ",\n"
          << "  \"total_wall_seconds\": " << std::chrono::duration<double>(finished - started).count() << ",\n"
          << "  \"user_cpu_seconds\": " << usage.ru_utime.tv_sec + usage.ru_utime.tv_usec / 1e6 << ",\n"
          << "  \"system_cpu_seconds\": " << usage.ru_stime.tv_sec + usage.ru_stime.tv_usec / 1e6 << ",\n"
          << "  \"peak_rss_kib\": " << usage.ru_maxrss << ",\n"
          << "  \"saved\": " << std::boolalpha << saved << "\n}\n";
  rclcpp::shutdown();
  return saved ? 0 : 1;
}
