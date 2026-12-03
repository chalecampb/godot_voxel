#ifndef VOXEL_TEST_VOXEL_DATA_LOD_CASCADE_H
#define VOXEL_TEST_VOXEL_DATA_LOD_CASCADE_H

namespace zylann::voxel::tests {

void test_voxel_data_lod_cascade_defers_until_parent_loaded();
void test_voxel_data_lod_cascade_multiple_edits_collapse();
void test_voxel_data_lod_cascade_chain_to_lod2();
void test_voxel_data_lod_cascade_immediate_when_parent_loaded();
void test_voxel_data_lod_cascade_drops_entry_when_source_unloaded();
void test_voxel_data_lod_cascade_reset_clears();

} // namespace zylann::voxel::tests

#endif // VOXEL_TEST_VOXEL_DATA_LOD_CASCADE_H
