#include "priority_dependency.h"
#include "../constants/voxel_constants.h"
#include "../util/math/funcs.h"
#include <cmath>

namespace zylann::voxel {

TaskPriority PriorityDependency::evaluate(uint8_t lod_index, uint8_t band2_priority, float *out_closest_distance_sq) {
	TaskPriority priority;
	ZN_ASSERT_RETURN_V(shared != nullptr, priority);

	const StdVector<Vector3f> &viewer_positions = shared->viewers;
	const unsigned int viewer_count = shared->viewers_count;

	const Vector3f block_position = world_position;

	// Large but finite: a viewer further than any real distance must still keep its true distance, and the int cast of
	// the square root below must stay in range.
	float closest_distance_sq = 1e12f;
	if (viewer_positions.size() == 0) {
		// Assume origin
		closest_distance_sq = math::length_squared(block_position);
	} else {
		for (unsigned int i = 0; i < viewer_count; ++i) {
			const float d = math::distance_squared(viewer_positions[i], block_position);
			if (d < closest_distance_sq) {
				closest_distance_sq = d;
			}
		}
	}

	if (out_closest_distance_sq != nullptr) {
		// Cancellation keeps the former cap: not every streaming path re-requests a dropped task.
		*out_closest_distance_sq =
				viewer_positions.size() == 0 ? closest_distance_sq : math::min(closest_distance_sq, 99999.f);
	}

	// TODO Any way to optimize out the sqrt? Maybe with a fast integer version?
	// I added it because the LOD modifier was not working with squared distances,
	// which led blocks to subdivide too much compared to their neighbors, making cracks more likely to happen
	const int distance = static_cast<int>(Math::sqrt(closest_distance_sq));

	// TODO Prioritizing LOD makes generation slower... but not prioritizing makes cracks more likely to appear...
	// This could be fixed by allowing the volume to preemptively request blocks of the next LOD?
	//
	// Higher lod indexes come first to allow the octree to subdivide.
	// Then comes distance, which is modified by how much in view the block is
	// priority += (constants::MAX_LOD - lod_index) * 10000;

	// Closer is higher priority. Decreases over distance.
	// Scaled by LOD because we segment priority by LOD too in band 1.
	priority.band0 = math::max(TaskPriority::BAND_MAX - math::arithmetic_rshift(distance, 4 + lod_index), 0);
	// Note: in the past, making lower LOD indices (aka closer detailed ones) have higher priority made cracks between
	// meshes more likely to appear somehow, so for a while I had it inverted. But that priority makes sense so I
	// changed it back. Will see later if that really causes any issue.
	priority.band1 = constants::MAX_LOD - lod_index;
	// A critical block (a viewer inside its parent box) is boosted just above the MESH/GENERATE band2 priority, so it
	// runs before other tasks of the same band2, while staying below band3.
	const bool critical = is_critical_for_any_viewer(viewer_positions, viewer_count);
	priority.band2 = band2_priority + (critical ? 1 : 0);
	priority.band3 = constants::TASK_PRIORITY_BAND3_DEFAULT;

	return priority;
}

bool PriorityDependency::is_critical_for_any_viewer(
		const StdVector<Vector3f> &viewer_positions,
		const unsigned int viewer_count
) const {
	// Zero half extent means never critical
	if (critical_box_half_extent.x <= 0.f || critical_box_half_extent.y <= 0.f || critical_box_half_extent.z <= 0.f) {
		return false;
	}
	for (unsigned int i = 0; i < viewer_count; ++i) {
		const Vector3f v = viewer_positions[i];
		if (std::abs(v.x - critical_box_center.x) <= critical_box_half_extent.x &&
				std::abs(v.y - critical_box_center.y) <= critical_box_half_extent.y &&
				std::abs(v.z - critical_box_center.z) <= critical_box_half_extent.z) {
			return true;
		}
	}
	return false;
}

void get_parent_block_box(
		const Vector3i block_position,
		const uint8_t lod,
		const int block_size,
		const float margin,
		Vector3f &out_center,
		Vector3f &out_half_extent
) {
	// The parent block is one LOD coarser, and contains the 2x2x2 blocks of that lod sharing its position >> 1
	const uint8_t parent_lod = lod + 1;
	const Vector3i parent_position(
			math::arithmetic_rshift(block_position.x, 1),
			math::arithmetic_rshift(block_position.y, 1),
			math::arithmetic_rshift(block_position.z, 1)
	);
	const float parent_size = static_cast<float>(block_size) * static_cast<float>(1 << parent_lod);
	const float half_size = parent_size * 0.5f;
	out_center = Vector3f(
			static_cast<float>(parent_position.x) * parent_size + half_size,
			static_cast<float>(parent_position.y) * parent_size + half_size,
			static_cast<float>(parent_position.z) * parent_size + half_size
	);
	out_half_extent = Vector3f(half_size + margin, half_size + margin, half_size + margin);
}

} // namespace zylann::voxel
