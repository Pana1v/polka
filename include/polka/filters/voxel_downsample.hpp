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

#ifndef POLKA__FILTERS__VOXEL_DOWNSAMPLE_HPP_
#define POLKA__FILTERS__VOXEL_DOWNSAMPLE_HPP_

#include "polka/types.hpp"

namespace polka
{

/// Replace 'cloud' with one centroid (x, y, z, intensity) per occupied voxel.
/// Same voxels, output order and point values as pcl::VoxelGrid, including
/// 'time' left at 0 and a too-small leaf leaving the cloud untouched. Sums are
/// taken in double, so a centroid can differ from PCL's by float rounding.
/// 'cloud' must hold only finite points, as the merge engine's output does.
void voxel_downsample(CloudT & cloud, float leaf_x, float leaf_y, float leaf_z);

}  // namespace polka

#endif  // POLKA__FILTERS__VOXEL_DOWNSAMPLE_HPP_
