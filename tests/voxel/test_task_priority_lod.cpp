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

} // namespace zylann::voxel::tests
