#include "priority_dependency.h"
#include "../constants/voxel_constants.h"
#include "../util/math/funcs.h"

namespace zylann::voxel {

TaskPriority PriorityDependency::evaluate(uint8_t lod_index, uint8_t band2_priority, float *out_closest_distance_sq) {
	TaskPriority priority;
	ZN_ASSERT_RETURN_V(shared != nullptr, priority);

	const StdVector<Vector3f> &viewer_positions = shared->viewers;
	const unsigned int viewer_count = shared->viewers_count;
	ZN_ASSERT_RETURN_V(viewer_count <= viewer_positions.size(), priority);

	const Vector3f block_position = world_position;

	// When there are no viewers, we can't really prioritize by distance.
	// For some tasks (meshing) it will likely cancel them.
	float closest_distance_sq = 999999.f;

	for (unsigned int i = 0; i < viewer_count; ++i) {
		const float d = math::distance_squared(viewer_positions[i], block_position);
		if (d < closest_distance_sq) {
			closest_distance_sq = d;
		}
	}

	if (out_closest_distance_sq != nullptr) {
		*out_closest_distance_sq = closest_distance_sq;
	}

	// TODO Any way to optimize out the sqrt? Maybe with a fast integer version?
	// I added it because the LOD modifier was not working with squared distances,
	// which led blocks to subdivide too much compared to their neighbors, making cracks more likely to happen
	const int distance = static_cast<int>(Math::sqrt(closest_distance_sq));

	// Subdivision is top-down: a block can only be shown once its parent is shown and its 8 siblings are loaded. So the
	// distance, counted in chunks of the block's own LOD, comes first: it schedules the whole chain of coarse blocks
	// around a viewer together with the fine ones. Within the same distance ring, coarser LODs run first.
	priority.band1 = math::max(TaskPriority::BAND_MAX - math::arithmetic_rshift(distance, 4 + lod_index), 0);
	priority.band0 = lod_index;
	priority.band2 = band2_priority;
	priority.band3 = constants::TASK_PRIORITY_BAND3_DEFAULT;

	return priority;
}

} // namespace zylann::voxel
