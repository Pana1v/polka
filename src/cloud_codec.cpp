// Copyright 2026 Panav Arpit Raaj <praajarpit@gmail.com>
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "polka/util/cloud_codec.hpp"

#include <pcl_conversions/pcl_conversions.h>

#include <cstring>

#include <sensor_msgs/msg/point_field.hpp>

namespace polka
{

namespace
{

void add_field(
  sensor_msgs::msg::PointCloud2 & msg, const char * name, uint32_t offset, uint8_t datatype)
{
  sensor_msgs::msg::PointField f;
  f.name = name;
  f.offset = offset;
  f.datatype = datatype;
  f.count = 1;
  msg.fields.push_back(f);
}

// Byte offset of a scalar field, or -1 when the message has none of that name and type.
int field_offset(const sensor_msgs::msg::PointCloud2 & msg, const char * name, uint8_t datatype)
{
  for (const auto & f : msg.fields) {
    if (f.name == name && f.datatype == datatype && f.count <= 1) {
      return static_cast<int>(f.offset);
    }
  }
  return -1;
}

}  // namespace

void packed_cloud_layout(
  PointTimeField time, uint32_t width, uint32_t height, bool is_dense,
  sensor_msgs::msg::PointCloud2 & msg)
{
  using sensor_msgs::msg::PointField;
  const bool with_time = time == PointTimeField::INCLUDE;

  msg.fields.clear();
  add_field(msg, "x", 0, PointField::FLOAT32);
  add_field(msg, "y", 4, PointField::FLOAT32);
  add_field(msg, "z", 8, PointField::FLOAT32);
  add_field(msg, "intensity", 12, PointField::FLOAT32);
  if (with_time) {
    add_field(msg, "time", 16, PointField::FLOAT64);
  }

  msg.height = height;
  msg.width = width;
  msg.is_bigendian = false;
  msg.is_dense = is_dense;
  msg.point_step = with_time ? kPackedStepXYZIT : kPackedStepXYZI;
  msg.row_step = msg.point_step * width;
}

void cloud_to_msg(
  const CloudT & cloud, PointTimeField time, sensor_msgs::msg::PointCloud2 & msg)
{
  // Trust width x height only when it describes every point; otherwise publish
  // the points as one unorganized row so the message is always self-consistent.
  const size_t n = cloud.size();
  const bool organized = static_cast<size_t>(cloud.width) * cloud.height == n;
  packed_cloud_layout(
    time, organized ? cloud.width : static_cast<uint32_t>(n), organized ? cloud.height : 1,
    cloud.is_dense, msg);
  const bool with_time = time == PointTimeField::INCLUDE;
  const uint32_t step = msg.point_step;
  msg.data.resize(n * step);

  // PointXYZIT: x y z pad (16 B) | intensity | pad | time. Repack without the pads.
  uint8_t * out = msg.data.data();
  for (const auto & p : cloud.points) {
    std::memcpy(out, p.data, 3 * sizeof(float));
    std::memcpy(out + 12, &p.intensity, sizeof(float));
    if (with_time) {
      std::memcpy(out + 16, &p.time, sizeof(double));
    }
    out += step;
  }
}

void cloud_from_msg(const sensor_msgs::msg::PointCloud2 & msg, CloudT & cloud)
{
  using sensor_msgs::msg::PointField;
  const int x = field_offset(msg, "x", PointField::FLOAT32);
  const int y = field_offset(msg, "y", PointField::FLOAT32);
  const int z = field_offset(msg, "z", PointField::FLOAT32);
  const int intensity = field_offset(msg, "intensity", PointField::FLOAT32);
  const int time = field_offset(msg, "time", PointField::FLOAT64);

  pcl_conversions::toPCL(msg.header, cloud.header);
  cloud.resize(static_cast<size_t>(msg.width) * msg.height);
  cloud.width = msg.width;
  cloud.height = msg.height;
  cloud.is_dense = msg.is_dense;

  // Every member is written, absent ones as 0: 'cloud' may hold a previous scan.
  // Fixed-size copies compile to plain loads and stores.
  const auto read = [](auto & out, const uint8_t * point, int offset) {
      out = 0;
      if (offset >= 0) {std::memcpy(&out, point + offset, sizeof(out));}
    };
  PointT * out = cloud.points.data();
  for (uint32_t r = 0; r < msg.height; ++r) {
    const uint8_t * in = msg.data.data() + static_cast<size_t>(r) * msg.row_step;
    for (uint32_t c = 0; c < msg.width; ++c, in += msg.point_step, ++out) {
      read(out->x, in, x);
      read(out->y, in, y);
      read(out->z, in, z);
      read(out->intensity, in, intensity);
      read(out->time, in, time);
    }
  }
}

}  // namespace polka
