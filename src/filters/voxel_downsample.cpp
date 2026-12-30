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

#include "polka/filters/voxel_downsample.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace polka
{

namespace
{

struct Voxel
{
  double x, y, z, intensity;
  uint32_t count;
};

// Open addressing from voxel index to its position in 'voxels'.
struct Slot
{
  uint32_t key;
  uint32_t voxel;  // position + 1; 0 marks an empty slot
};

// std::floor without a libm call: the baseline x86-64 target has no rounding instruction.
int floor_int(float v)
{
  const int i = static_cast<int>(v);
  return i - (static_cast<float>(i) > v);
}

// Sort by key, 11 bits per pass. Keys are unique, so only the key decides the order.
void radix_sort(
  std::vector<std::pair<uint32_t, uint32_t>> & items,
  std::vector<std::pair<uint32_t, uint32_t>> & scratch, uint32_t max_key)
{
  scratch.resize(items.size());
  for (int shift = 0; shift < 32 && (max_key >> shift) != 0; shift += 11) {
    uint32_t start[2048] = {};
    for (const auto & it : items) {
      ++start[(it.first >> shift) & 2047];
    }
    uint32_t sum = 0;
    for (auto & s : start) {
      sum += std::exchange(s, sum);
    }
    for (const auto & it : items) {
      scratch[start[(it.first >> shift) & 2047]++] = it;
    }
    items.swap(scratch);
  }
}

size_t hash_slot(uint32_t key, size_t mask)
{
  return (key * 0x9E3779B97F4A7C15ull >> 32) & mask;
}

}  // namespace

void voxel_downsample(CloudT & cloud, float leaf_x, float leaf_y, float leaf_z)
{
  if (cloud.empty()) {return;}
  const float inv[3] = {1.0f / leaf_x, 1.0f / leaf_y, 1.0f / leaf_z};

  // Eigen maps: all four lanes in one SIMD min/max.
  Eigen::Array4f lo = cloud[0].getArray4fMap(), hi = lo;
  for (const auto & p : cloud) {
    lo = lo.min(p.getArray4fMap());
    hi = hi.max(p.getArray4fMap());
  }

  // The voxel index must fit 32 bits (PCL's limit); else leave the cloud as is.
  double cells = 1.0;
  for (int a = 0; a < 3; ++a) {
    cells *= std::floor((hi[a] - lo[a]) * inv[a]) + 1.0;
  }
  if (!(cells <= std::numeric_limits<int32_t>::max())) {return;}

  int min_cell[3];
  uint32_t div[3];
  for (int a = 0; a < 3; ++a) {
    min_cell[a] = static_cast<int>(std::floor(lo[a] * inv[a]));
    div[a] = static_cast<uint32_t>(
      static_cast<int>(std::floor(hi[a] * inv[a])) - min_cell[a] + 1);
  }

  // Scratch space, kept between calls so a steady stream allocates nothing.
  static thread_local std::vector<Voxel> voxels;
  static thread_local std::vector<Slot> table;
  static thread_local std::vector<std::pair<uint32_t, uint32_t>> order, scratch;
  voxels.clear();
  if (table.empty()) {table.resize(1 << 16);}
  std::fill(table.begin(), table.end(), Slot{0, 0});
  size_t mask = table.size() - 1;

  uint32_t last_key = 0, last_voxel = 0;  // neighbouring points often share a voxel
  for (const auto & p : cloud) {
    uint32_t cell[3];
    for (int a = 0; a < 3; ++a) {
      cell[a] = static_cast<uint32_t>(floor_int(p.data[a] * inv[a]) - min_cell[a]);
    }
    const uint32_t key = cell[0] + div[0] * (cell[1] + div[1] * cell[2]);

    if (last_voxel == 0 || key != last_key) {
      size_t s = hash_slot(key, mask);
      while (table[s].voxel != 0 && table[s].key != key) {
        s = (s + 1) & mask;
      }
      if (table[s].voxel == 0) {
        voxels.push_back({0.0, 0.0, 0.0, 0.0, 0});
        table[s] = {key, static_cast<uint32_t>(voxels.size())};
      }
      last_key = key;
      last_voxel = table[s].voxel;
    }
    Voxel & v = voxels[last_voxel - 1];
    v.x += p.x;
    v.y += p.y;
    v.z += p.z;
    v.intensity += p.intensity;
    ++v.count;

    if (voxels.size() * 2 > table.size()) {  // keep the table at most half full
      std::vector<Slot> grown(table.size() * 2, Slot{0, 0});
      mask = grown.size() - 1;
      for (const Slot & old : table) {
        if (old.voxel == 0) {continue;}
        size_t g = hash_slot(old.key, mask);
        while (grown[g].voxel != 0) {
          g = (g + 1) & mask;
        }
        grown[g] = old;
      }
      table.swap(grown);
    }
  }

  // Ascending voxel index, the order pcl::VoxelGrid emits.
  order.clear();
  for (const Slot & s : table) {
    if (s.voxel != 0) {order.emplace_back(s.key, s.voxel - 1);}
  }
  radix_sort(order, scratch, div[0] * div[1] * div[2] - 1);

  // A new vector, as pcl::VoxelGrid's output was: the large input buffer is freed
  // here instead of living on behind a few points.
  decltype(cloud.points) points(order.size());
  for (size_t i = 0; i < order.size(); ++i) {
    const Voxel & v = voxels[order[i].second];
    PointT & o = points[i];
    o.x = static_cast<float>(v.x / v.count);
    o.y = static_cast<float>(v.y / v.count);
    o.z = static_cast<float>(v.z / v.count);
    o.intensity = static_cast<float>(v.intensity / v.count);
    o.time = 0.0;
  }
  cloud.points.swap(points);
  cloud.width = static_cast<uint32_t>(cloud.size());
  cloud.height = 1;
  cloud.is_dense = true;
}

}  // namespace polka
