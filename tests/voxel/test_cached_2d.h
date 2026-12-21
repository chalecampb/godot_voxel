#ifndef VOXEL_TESTS_CACHED_2D_H
#define VOXEL_TESTS_CACHED_2D_H

namespace zylann::voxel::tests {

void test_cached_2d_field_exact_at_lattice_points();
void test_cached_2d_field_bilinear_between_nodes();
void test_cached_2d_field_batch_order_independent();
void test_cached_2d_field_reuses_nodes();
void test_cached_2d_field_eviction_bounded_and_correct();
void test_cached_2d_field_threads();
void test_cached_2d_field_node_range();
void test_cached_2d_field_node_range_rejects_non_finite_nodes();
void test_cached_2d_field_non_finite_inputs();

void test_cached_2d_node_exact_at_lattice_points();
void test_cached_2d_node_interpolates_between_nodes();
void test_cached_2d_node_rejects_invalid_setup();
void test_cached_2d_node_reports_inner_compile_error();
void test_cached_2d_node_recompile_applies_function_edit();
void test_cached_2d_node_rejects_cycles();
void test_cached_2d_node_save_load();
void test_cached_2d_node_range_is_sound();
void test_cached_2d_node_multiple_and_constant();
void test_cached_2d_node_block_order_independent();
#ifdef VOXEL_ENABLE_GPU
void test_cached_2d_node_shader_equals_function_expansion();
void test_cached_2d_node_shader_inside_function();
#endif

} // namespace zylann::voxel::tests

#endif // VOXEL_TESTS_CACHED_2D_H
