#ifndef VOXEL_TESTS_DEBUG_SAMPLE_GPU_H
#define VOXEL_TESTS_DEBUG_SAMPLE_GPU_H

namespace zylann::voxel::tests {

void test_debug_sample_gpu_input_y();
void test_debug_sample_gpu_curve_matches_cpu();
void test_debug_sample_gpu_empty_input();
void test_debug_sample_gpu_multiple_work_groups();
void test_debug_sample_gpu_off_render_thread();
void test_debug_sample_gpu_work_group_limit();

} // namespace zylann::voxel::tests

#endif // VOXEL_TESTS_DEBUG_SAMPLE_GPU_H
