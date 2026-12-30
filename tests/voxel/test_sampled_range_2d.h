#ifndef VOXEL_TESTS_SAMPLED_RANGE_2D_H
#define VOXEL_TESTS_SAMPLED_RANGE_2D_H

namespace zylann::voxel::tests {

void test_sampled_range_2d_values_equal_the_inlined_function();
void test_sampled_range_2d_range_is_sampled_values_plus_margin();
void test_sampled_range_2d_range_covers_both_ends_of_y();
void test_sampled_range_2d_falls_back_to_range_analysis();
void test_sampled_range_2d_is_thread_safe();
void test_sampled_range_2d_rejects_empty_blocks_only();
void test_sampled_range_2d_rejects_invalid_setup();
#ifdef VOXEL_ENABLE_GPU
void test_sampled_range_2d_shader_equals_function_expansion();
#endif

} // namespace zylann::voxel::tests

#endif // VOXEL_TESTS_SAMPLED_RANGE_2D_H
