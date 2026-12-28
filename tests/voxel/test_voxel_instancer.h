#ifndef VOXEL_TESTS_VOXEL_INSTANCER_H
#define VOXEL_TESTS_VOXEL_INSTANCER_H

namespace zylann::voxel::tests {

void test_instance_data_serialization();
void test_instance_generator_material_filter_issue774();
void test_instance_generator_min_height_noise_default_is_inert();
void test_instance_generator_min_height_noise_moves_the_limit();
void test_instance_generator_min_height_noise_is_world_space_across_blocks_and_lod();
void test_instance_generator_min_height_noise_is_deterministic();
void test_instance_generator_min_height_noise_with_falloff();
void test_instance_generator_min_height_noise_properties_round_trip();

} // namespace zylann::voxel::tests

#endif // VOXEL_TESTS_VOXEL_INSTANCER_H
