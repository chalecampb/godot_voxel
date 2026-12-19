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
void test_cached_2d_field_non_finite_inputs();

} // namespace zylann::voxel::tests

#endif // VOXEL_TESTS_CACHED_2D_H
