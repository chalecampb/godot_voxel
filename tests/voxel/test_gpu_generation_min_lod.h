#ifndef VOXEL_TESTS_GPU_GENERATION_MIN_LOD_H
#define VOXEL_TESTS_GPU_GENERATION_MIN_LOD_H

namespace zylann::voxel::tests {

void test_gpu_generation_min_lod_default_routes_every_lod_like_before();
void test_gpu_generation_min_lod_splits_generation_by_lod();
#ifdef VOXEL_ENABLE_GPU
void test_gpu_generation_min_lod_property_of_lod_terrain();
#endif

} // namespace zylann::voxel::tests

#endif // VOXEL_TESTS_GPU_GENERATION_MIN_LOD_H
