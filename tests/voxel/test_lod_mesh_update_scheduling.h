#ifndef VOXEL_TESTS_LOD_MESH_UPDATE_SCHEDULING_H
#define VOXEL_TESTS_LOD_MESH_UPDATE_SCHEDULING_H

namespace zylann::voxel::tests {

void test_edited_block_awaiting_first_load_is_requeued();
void test_unloaded_or_inactive_block_is_not_requeued_by_first_load_rule();

} // namespace zylann::voxel::tests

#endif // VOXEL_TESTS_LOD_MESH_UPDATE_SCHEDULING_H
