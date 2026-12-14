#include "test_pending_mesh_update_removal.h"
#include "../../terrain/variable_lod/voxel_lod_terrain_update_task.h"
#include "../../util/testing/test_macros.h"

namespace zylann::voxel::tests {

// Requirements: WRLD-21
// Removing a pending mesh update moves the last entry into its slot. The moved block's index has to follow,
// otherwise removing that block later writes past the end of the list and corrupts the heap (NGP #1729).
void test_pending_mesh_update_removal_keeps_moved_index_valid() {
	VoxelLodTerrainUpdateData::Lod lod;
	const Vector3i positions[] = { Vector3i(0, 0, 0), Vector3i(1, 0, 0), Vector3i(2, 0, 0) };

	for (const Vector3i pos : positions) {
		VoxelLodTerrainUpdateData::MeshBlockState &block = lod.mesh_map_state.map[pos];
		block.visual_active = true;
		VoxelLodTerrainUpdateTask::schedule_mesh_update(block, pos, lod.mesh_blocks_pending_update, true);
	}

	VoxelLodTerrainUpdateData::MeshBlockState &first = lod.mesh_map_state.map[positions[0]];
	VoxelLodTerrainUpdateData::MeshBlockState &middle = lod.mesh_map_state.map[positions[1]];
	VoxelLodTerrainUpdateData::MeshBlockState &last = lod.mesh_map_state.map[positions[2]];
	ZN_TEST_ASSERT(lod.mesh_blocks_pending_update.size() == 3);
	ZN_TEST_ASSERT(last.update_list_index == 2);

	// The last entry moves into the freed slot.
	VoxelLodTerrainUpdateData::remove_pending_mesh_update(lod, first);
	ZN_TEST_ASSERT(first.update_list_index == -1);
	ZN_TEST_ASSERT(lod.mesh_blocks_pending_update.size() == 2);
	ZN_TEST_ASSERT(last.update_list_index == 0);
	ZN_TEST_ASSERT(lod.mesh_blocks_pending_update[0].position == positions[2]);

	VoxelLodTerrainUpdateData::remove_pending_mesh_update(lod, last);
	ZN_TEST_ASSERT(middle.update_list_index == 0);
	ZN_TEST_ASSERT(lod.mesh_blocks_pending_update.size() == 1);
	ZN_TEST_ASSERT(lod.mesh_blocks_pending_update[0].position == positions[1]);

	// Removing the final entry moves nothing, and a block that is not queued is left alone.
	VoxelLodTerrainUpdateData::remove_pending_mesh_update(lod, middle);
	VoxelLodTerrainUpdateData::remove_pending_mesh_update(lod, middle);
	ZN_TEST_ASSERT(middle.update_list_index == -1);
	ZN_TEST_ASSERT(lod.mesh_blocks_pending_update.empty());
}

} // namespace zylann::voxel::tests
