#ifndef VOXEL_TESTS_VOXEL_INSTANCER_H
#define VOXEL_TESTS_VOXEL_INSTANCER_H

namespace zylann::voxel::tests {

void test_instance_data_serialization();
void test_instance_generator_material_filter_issue774();
void test_instance_generator_sdf_snap_discard_misses();
void test_instance_generator_sdf_snap_fallback_picks_nearest_sample();

} // namespace zylann::voxel::tests

#endif // VOXEL_TESTS_VOXEL_INSTANCER_H
