#ifndef VOXEL_TESTS_MULTIMESH_INSTANCE_DECODE_H
#define VOXEL_TESTS_MULTIMESH_INSTANCE_DECODE_H

namespace zylann::voxel::tests {

void test_multimesh_instance_stride();
void test_multimesh_decode_plain_stride();
void test_multimesh_decode_skips_color_and_custom_data();
void test_multimesh_decode_stride_16_sentinel();
void test_multimesh_decode_empty_input();
void test_multimesh_decode_clamps_count_to_buffer();

} // namespace zylann::voxel::tests

#endif // VOXEL_TESTS_MULTIMESH_INSTANCE_DECODE_H
