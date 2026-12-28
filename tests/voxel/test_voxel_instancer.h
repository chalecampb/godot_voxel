#ifndef VOXEL_TESTS_VOXEL_INSTANCER_H
#define VOXEL_TESTS_VOXEL_INSTANCER_H

namespace zylann::voxel::tests {

void test_instance_data_serialization();
void test_instance_generator_material_filter_issue774();
void test_instance_generator_geometry_seeding_reproduces_unchanged_triangles();
void test_instance_generator_geometry_seeding_survives_sdf_edit();
void test_instance_generator_geometry_seeding_layer_decorrelation();
void test_instance_generator_geometry_seeding_density();
void test_instance_generator_geometry_seeding_modes();

} // namespace zylann::voxel::tests

#endif // VOXEL_TESTS_VOXEL_INSTANCER_H
