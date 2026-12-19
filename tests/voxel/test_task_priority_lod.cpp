#include "test_task_priority_lod.h"
#include "../../constants/voxel_constants.h"
#include "../../engine/priority_dependency.h"
#include "../../util/memory/memory.h"
#include "../../util/testing/test_macros.h"

namespace zylann::voxel::tests {

namespace {

TaskPriority evaluate_at(
		const std::shared_ptr<PriorityDependency::ViewersData> &viewers,
		const Vector3f block_position,
		const uint8_t lod_index
) {
	PriorityDependency dependency;
	dependency.shared = viewers;
	dependency.world_position = block_position;
	dependency.drop_distance_squared = 1e12f;
	return dependency.evaluate(lod_index, constants::TASK_PRIORITY_MESH_BAND2, nullptr);
}

// Block of 32 voxels, so the critical margin is half a LOD0 mesh block (16 voxels), as in the terrain update task.
const int TEST_BLOCK_SIZE = 32;
const float TEST_CRITICAL_MARGIN = 16.f;

// Evaluates the block at `block_position` in the lattice of `lod`, at its world center, optionally with its critical box.
TaskPriority evaluate_block_at(
		const std::shared_ptr<PriorityDependency::ViewersData> &viewers,
		const Vector3i block_position,
		const uint8_t lod_index,
		const bool with_critical_box
) {
	const float lod_block_size = static_cast<float>(TEST_BLOCK_SIZE) * static_cast<float>(1 << lod_index);
	const Vector3f block_origin(
			static_cast<float>(block_position.x) * lod_block_size,
			static_cast<float>(block_position.y) * lod_block_size,
			static_cast<float>(block_position.z) * lod_block_size
	);
	PriorityDependency dependency;
	dependency.shared = viewers;
	const float half_block = lod_block_size * 0.5f;
	dependency.world_position = Vector3f(block_origin.x + half_block, block_origin.y + half_block, block_origin.z + half_block);
	dependency.drop_distance_squared = 1e12f;
	if (with_critical_box) {
		get_parent_block_box(
				block_position,
				lod_index,
				TEST_BLOCK_SIZE,
				TEST_CRITICAL_MARGIN,
				dependency.critical_box_center,
				dependency.critical_box_half_extent
		);
	}
	return dependency.evaluate(lod_index, constants::TASK_PRIORITY_MESH_BAND2, nullptr);
}

} // namespace

// Requirements: WRLD-21
void test_task_priority_lod_subdivision_order() {
	std::shared_ptr<PriorityDependency::ViewersData> viewers = make_shared_instance<PriorityDependency::ViewersData>();
	viewers->viewers.resize(1);
	viewers->viewers[0] = Vector3f(256, 106, 80);
	viewers->viewers_count = 1;

	const TaskPriority coarse_near = evaluate_at(viewers, Vector3f(272, 16, 16), 3);
	const TaskPriority coarse_far = evaluate_at(viewers, Vector3f(1040, 16, 16), 3);
	const TaskPriority fine_near = evaluate_at(viewers, Vector3f(262, 106, 80), 0);
	const TaskPriority fine_far = evaluate_at(viewers, Vector3f(464, 112, 80), 0);

	// A coarse block around the viewer is needed before fine blocks further away can ever be shown
	ZN_TEST_ASSERT(coarse_near > fine_far);
	// Same distance ring: the parent LOD comes first
	ZN_TEST_ASSERT(coarse_near > fine_near);
	// Same LOD: closer comes first
	ZN_TEST_ASSERT(fine_near > fine_far);
	// A far coarse block does not outrank a near fine block
	ZN_TEST_ASSERT(fine_near > coarse_far);
}

// Requirements: WRLD-21
void test_task_priority_lod_distance_beyond_former_clamp() {
	std::shared_ptr<PriorityDependency::ViewersData> viewers = make_shared_instance<PriorityDependency::ViewersData>();
	viewers->viewers.resize(1);
	viewers->viewers[0] = Vector3f(256, 106, 80);
	viewers->viewers_count = 1;

	// About 130 m from the viewer
	const TaskPriority lod1_near = evaluate_at(viewers, Vector3f(256, 106, 210), 1);
	// About 900 m from the viewer: beyond the former 316 m clamp of the distance, which made it look as near as 316 m
	const TaskPriority lod2_far = evaluate_at(viewers, Vector3f(256, 106, 980), 2);

	ZN_TEST_ASSERT(lod1_near > lod2_far);
}

// Requirements: WRLD-21
void test_task_priority_lod_critical_parent_box() {
	std::shared_ptr<PriorityDependency::ViewersData> viewers = make_shared_instance<PriorityDependency::ViewersData>();
	viewers->viewers.resize(1);
	viewers->viewers[0] = Vector3f(256, 106, 80);
	viewers->viewers_count = 1;

	// Both sides of the x = 256 seam are critical: LOD0 blocks 7 and 8 (x in [224, 256) and [256, 288)).
	const TaskPriority left_of_seam = evaluate_block_at(viewers, Vector3i(7, 3, 2), 0, true);
	const TaskPriority right_of_seam = evaluate_block_at(viewers, Vector3i(8, 3, 2), 0, true);
	ZN_TEST_ASSERT(left_of_seam.band2 == constants::TASK_PRIORITY_MESH_BAND2 + 1);
	ZN_TEST_ASSERT(right_of_seam.band2 == constants::TASK_PRIORITY_MESH_BAND2 + 1);

	// A block whose parent box excludes the viewer is not boosted: same priority as without a box
	const TaskPriority outside_box = evaluate_block_at(viewers, Vector3i(12, 3, 2), 0, true);
	ZN_TEST_ASSERT(outside_box == evaluate_block_at(viewers, Vector3i(12, 3, 2), 0, false));
	ZN_TEST_ASSERT(outside_box.band2 == constants::TASK_PRIORITY_MESH_BAND2);

	// A far LOD1 sibling inside the viewer's parent box (about 130 m) outranks a nearer non-critical LOD1 block
	// (the viewer's own LOD1 block, about 37 m)
	const TaskPriority lod1_nearer = evaluate_block_at(viewers, Vector3i(4, 1, 1), 1, false);
	const TaskPriority lod1_far_sibling = evaluate_block_at(viewers, Vector3i(5, 0, 0), 1, true);
	ZN_TEST_ASSERT(lod1_far_sibling > lod1_nearer);

	// A far LOD2 sibling inside the viewer's parent box (about 238 m) outranks a nearer non-critical LOD2 block
	// (the viewer's own LOD2 block, about 78 m)
	const TaskPriority lod2_nearer = evaluate_block_at(viewers, Vector3i(2, 0, 0), 2, false);
	const TaskPriority lod2_far_sibling = evaluate_block_at(viewers, Vector3i(3, 1, 1), 2, true);
	ZN_TEST_ASSERT(lod2_far_sibling > lod2_nearer);
}

} // namespace zylann::voxel::tests

