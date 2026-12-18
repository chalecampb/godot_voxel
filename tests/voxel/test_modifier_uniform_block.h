#ifndef VOXEL_TESTS_MODIFIER_UNIFORM_BLOCK_H
#define VOXEL_TESTS_MODIFIER_UNIFORM_BLOCK_H

namespace zylann::voxel::tests {

void test_modifier_applies_over_uniform_block();
void test_modifier_uniform_block_shortcut_kept_without_modifier();
void test_modifier_invalidation_box_contains_fractional_aabb();
void test_modifier_stack_applies_to_fractional_high_face();

} // namespace zylann::voxel::tests

#endif // VOXEL_TESTS_MODIFIER_UNIFORM_BLOCK_H
