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

#include <gtest/gtest.h>

#include <pcl/filters/voxel_grid.h>

#include <random>

#include <pcl/impl/pcl_base.hpp>
#include <pcl/filters/impl/voxel_grid.hpp>

#include "polka/filters/voxel_downsample.hpp"

namespace
{

polka::CloudT::Ptr random_cloud(size_t n, float extent)
{
  std::mt19937 rng(7);
  std::uniform_real_distribution<float> xyz(-extent, extent), intensity(0.0f, 255.0f);
  auto cloud = std::make_shared<polka::CloudT>();
  cloud->resize(n);
  for (auto & p : *cloud) {
    p.x = xyz(rng);
    p.y = xyz(rng);
    p.z = xyz(rng) * 0.1f;
    p.intensity = intensity(rng);
    p.time = 1.7e9;
  }
  return cloud;
}

void expect_matches_pcl(size_t n, float extent, float leaf)
{
  auto cloud = random_cloud(n, extent);
  pcl::VoxelGrid<polka::PointT> vg;
  vg.setInputCloud(cloud);
  vg.setLeafSize(leaf, leaf, leaf);
  polka::CloudT expected;
  vg.filter(expected);

  polka::CloudT out;
  if (polka::voxel_downsample(*cloud, leaf, leaf, leaf, out)) {
    *cloud = out;
  }

  ASSERT_EQ(cloud->size(), expected.size());
  for (size_t i = 0; i < expected.size(); ++i) {
    EXPECT_NEAR((*cloud)[i].x, expected[i].x, 1e-4);
    EXPECT_NEAR((*cloud)[i].y, expected[i].y, 1e-4);
    EXPECT_NEAR((*cloud)[i].z, expected[i].z, 1e-4);
    EXPECT_NEAR((*cloud)[i].intensity, expected[i].intensity, 1e-2);
    EXPECT_EQ((*cloud)[i].time, expected[i].time);
  }
}

}  // namespace

// Many points per voxel.
TEST(VoxelDownsample, DenseCloudMatchesPcl)
{
  expect_matches_pcl(20000, 2.0f, 0.2f);
}

// More voxels than the table's first size, so it has to grow.
TEST(VoxelDownsample, SparseCloudMatchesPcl)
{
  expect_matches_pcl(80000, 40.0f, 0.05f);
}

// A leaf too small for 32-bit voxel indices leaves the cloud alone.
TEST(VoxelDownsample, TinyLeafKeepsCloud)
{
  expect_matches_pcl(100, 100.0f, 1e-4f);
}
