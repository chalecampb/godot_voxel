#include "test_lod_mesh_update_scheduling.h"
#include "../../terrain/variable_lod/voxel_lod_terrain_update_task.h"
#include "../../util/testing/test_macros.h"

namespace zylann::voxel::tests {

using MeshBlockState = VoxelLodTerrainUpdateData::MeshBlockState;
using MeshState = VoxelLodTerrainUpdateData::MeshState;
using MeshToUpdate = VoxelLodTerrainUpdateData::MeshToUpdate;

// Requirements: WRLD-10, WRLD-17, WRLD-21
// A block edited while its first collision (or visual) load is still in flight has a stale result arriving, so
// its loaded flag stays false. It must be re-queued for an update, otherwise nothing ever schedules it again.
void test_edited_block_awaiting_first_load_is_requeued() {
	const MeshState starts[] = { VoxelLodTerrainUpdateData::MESH_UPDATE_SENT,
		VoxelLodTerrainUpdateData::MESH_UP_TO_DATE };

	for (const MeshState start : starts) {
		// Collision awaiting its first load
		{
			MeshBlockState block;
			block.state = start;
			block.collision_viewers.add();
			StdVector<MeshToUpdate> pending;
			VoxelLodTerrainUpdateTask::schedule_mesh_update(block, Vector3i(), pending, false);
			ZN_TEST_ASSERT(block.state == VoxelLodTerrainUpdateData::MESH_UPDATE_NOT_SENT);
			ZN_TEST_ASSERT(pending.size() == 1);
		}
		// Visuals awaiting their first load
		{
			MeshBlockState block;
			block.state = start;
			block.mesh_viewers.add();
			StdVector<MeshToUpdate> pending;
			VoxelLodTerrainUpdateTask::schedule_mesh_update(block, Vector3i(), pending, true);
			ZN_TEST_ASSERT(block.state == VoxelLodTerrainUpdateData::MESH_UPDATE_NOT_SENT);
			ZN_TEST_ASSERT(pending.size() == 1);
		}
	}
}

// Requirements: WRLD-10, WRLD-17, WRLD-21
void test_unloaded_or_inactive_block_is_not_requeued_by_first_load_rule() {
	// Never updated: the visibility system schedules it when needed, it must not be queued here.
	{
		MeshBlockState block;
		block.state = VoxelLodTerrainUpdateData::MESH_NEVER_UPDATED;
		block.collision_viewers.add();
		StdVector<MeshToUpdate> pending;
		VoxelLodTerrainUpdateTask::schedule_mesh_update(block, Vector3i(), pending, false);
		ZN_TEST_ASSERT(block.state != VoxelLodTerrainUpdateData::MESH_UPDATE_NOT_SENT);
		ZN_TEST_ASSERT(pending.size() == 0);
	}
	// Already loaded and inactive: stays as needing an update, not queued.
	{
		MeshBlockState block;
		block.state = VoxelLodTerrainUpdateData::MESH_UP_TO_DATE;
		block.collision_viewers.add();
		block.collision_loaded = true;
		StdVector<MeshToUpdate> pending;
		VoxelLodTerrainUpdateTask::schedule_mesh_update(block, Vector3i(), pending, false);
		ZN_TEST_ASSERT(block.state == VoxelLodTerrainUpdateData::MESH_NEED_UPDATE);
		ZN_TEST_ASSERT(pending.size() == 0);
	}
}

} // namespace zylann::voxel::tests
