#ifndef VOXEL_TESTS_CELL_NOISE_NODES_H
#define VOXEL_TESTS_CELL_NOISE_NODES_H

namespace zylann::voxel::tests {

void test_slope_cell_noise_zero_slope();
void test_slope_cell_noise_matches_reference();
void test_slope_cell_noise_batch_independent();
void test_slope_cell_noise_range_contains_samples();
void test_slope_cell_noise_rejects_invalid_params();
void test_slope_cell_noise_shader();
void test_hash_cellular_zero_jitter();
void test_hash_cellular_matches_reference();
void test_hash_cellular_batch_independent();
void test_hash_cellular_range_contains_samples();
void test_hash_cellular_rejects_invalid_params();
void test_hash_cellular_shader();

} // namespace zylann::voxel::tests

#endif // VOXEL_TESTS_CELL_NOISE_NODES_H
