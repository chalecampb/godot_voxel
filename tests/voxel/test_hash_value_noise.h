#ifndef VOXEL_TESTS_HASH_VALUE_NOISE_H
#define VOXEL_TESTS_HASH_VALUE_NOISE_H

namespace zylann::voxel::tests {

void test_hash_value_noise_lattice_matches_integer_reference();
void test_hash_value_noise_derivatives_match_finite_difference();
void test_hash_value_noise_corner_range();
void test_hash_value_noise_graph_evaluates_outputs();
void test_hash_value_noise_node_range();
void test_hash_value_noise_shader_generation();
void test_hash_2d_node_matches_reference();
void test_hash_2d_node_range();
void test_hash_2d_node_shader_generation();

} // namespace zylann::voxel::tests

#endif // VOXEL_TESTS_HASH_VALUE_NOISE_H
