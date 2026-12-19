#ifndef VOXEL_TESTS_PLANE_ENVELOPE_NODE_H
#define VOXEL_TESTS_PLANE_ENVELOPE_NODE_H

namespace zylann::voxel::tests {

void test_plane_envelope_two_peaks();
void test_plane_envelope_gradients_hand_computed();
void test_plane_envelope_plane_tie();
void test_plane_envelope_peak_tie();
void test_plane_envelope_empty_gives_floor();
void test_plane_envelope_batch_independent();
void test_plane_envelope_range_contains_samples();
void test_plane_envelope_rejects_invalid_params();
void test_plane_envelope_shader_rejects_zero_planes();
void test_plane_envelope_save_load();
void test_plane_envelope_shader();

} // namespace zylann::voxel::tests

#endif // VOXEL_TESTS_PLANE_ENVELOPE_NODE_H
