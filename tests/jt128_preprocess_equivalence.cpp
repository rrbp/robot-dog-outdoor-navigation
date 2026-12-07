// Compile with the fast_livo pre target's flags and link against its rebuilt libpre.a.
// No ROS node, bag replay, sensor, or robot connection is needed.
#include "preprocess.h"

#include <array>
#include <cstring>
#include <iostream>
#include <stdexcept>

int main()
{
  using Field = sensor_msgs::msg::PointField;
  using Cloud = sensor_msgs::msg::PointCloud2;
  constexpr double epoch = 1794499200.0;
  constexpr float blind = 0.5f;
  size_t cases = 0;
  size_t points = 0;

  for (const bool organized : {false, true})
  {
    auto msg = std::make_shared<Cloud>();
    msg->width = organized ? 27 : 105;
    msg->height = organized ? 5 : 1;
    msg->point_step = organized ? 39 : 26;
    msg->row_step = msg->point_step * msg->width + (organized ? 13 : 0);
    msg->header.stamp.sec = static_cast<int32_t>(epoch);
    msg->header.stamp.nanosec = 250000;
    msg->is_dense = true;
    msg->data.resize(msg->row_step * msg->height, 0xa5);
    const std::array<const char *, 6> names{"x", "y", "z", "intensity", "timestamp", "ring"};
    const std::array<uint32_t, 6> offsets = organized ? std::array<uint32_t, 6>{15, 27, 1, 33, 5, 23}
                                                      : std::array<uint32_t, 6>{0, 4, 8, 12, 16, 24};
    for (int f : {5, 2, 4, 0, 3, 1})
    {
      Field field;
      field.name = names[f];
      field.offset = offsets[f];
      field.count = 1;
      field.datatype = f == 4 ? Field::FLOAT64 : f == 5 ? Field::UINT16 : Field::FLOAT32;
      msg->fields.push_back(field);
    }

    for (uint32_t i = 0; i < msg->width * msg->height; ++i)
    {
      auto *data = msg->data.data() + (i / msg->width) * msg->row_step + (i % msg->width) * msg->point_step;
      // Includes blind-zone points, exact boundary points, and a unique source-index marker.
      const std::array<float, 4> values{i % 11 == 0 ? 0.25f : i % 7 == 0 ? blind : 2.0f + i * 0.03f,
                                        i % 7 == 0 ? 0.0f : -0.1f, 0.0f, i + 0.125f};
      // Exercise signed sub-ms times, unsorted times, and many ties.
      const double timestamp = stamp2Sec(msg->header.stamp) + (static_cast<int>((i * 7) % 17) - 5) * 0.000113;
      const uint16_t ring = i % 128;
      for (int f = 0; f < 4; ++f) std::memcpy(data + offsets[f], &values[f], sizeof(float));
      std::memcpy(data + offsets[4], &timestamp, sizeof(timestamp));
      std::memcpy(data + offsets[5], &ring, sizeof(ring));
    }

    pcl::PointCloud<xt32_ros::Point> input;
    pcl::fromROSMsg(*msg, input);
    for (const int stride : {1, 2, 3, 4, 7, 256})
    {
      PointCloudXYZI expected;
      const double scan_start = stamp2Sec(msg->header.stamp);
      for (size_t i = 0; i < input.size(); i += stride)
      {
        const auto &p = input[i];
        if (p.x * p.x + p.y * p.y + p.z * p.z < double(blind) * blind) continue;
        PointType point{};
        point.x = p.x;
        point.y = p.y;
        point.z = p.z;
        point.intensity = p.intensity;
        point.curvature = (p.timestamp - scan_start) * 1000.0;
        expected.push_back(point);
      }
      std::sort(expected.begin(), expected.end(),
                [](const PointType &a, const PointType &b) { return a.curvature < b.curvature; });

      Preprocess preprocess;
      preprocess.set(false, JT128, blind, stride);
      PointCloudXYZI::Ptr actual(new PointCloudXYZI);
      preprocess.process(msg, actual);
      if (actual->size() != expected.size() || actual->width != expected.width || actual->height != expected.height)
        throw std::runtime_error("cloud dimensions differ");
      for (size_t i = 0; i < actual->size(); ++i)
      {
        const auto &a = (*actual)[i];
        const auto &b = expected[i];
        const float got[]{a.x, a.y, a.z, a.intensity, a.curvature, a.normal_x, a.normal_y, a.normal_z};
        const float want[]{b.x, b.y, b.z, b.intensity, b.curvature, b.normal_x, b.normal_y, b.normal_z};
        if (std::memcmp(got, want, sizeof(got)) != 0)
          throw std::runtime_error("output differs at stride " + std::to_string(stride) + ", point " + std::to_string(i));
      }
      ++cases;
      points += actual->size();
    }
  }
  std::cout << "{\"comparisons_passed\":" << cases << ",\"output_points_bit_exact\":" << points
            << ",\"strides\":[1,2,3,4,7,256],\"layouts\":[\"packed_26B\",\"reordered_row_padded_39B\"]}\n";
}
