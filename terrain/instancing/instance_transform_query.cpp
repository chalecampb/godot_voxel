#include "instance_transform_query.h"
#include "../../util/math/conv.h"

namespace zylann::voxel {

void append_world_transforms_in_area(
		const StdVector<Transform3f> &local_transforms,
		const Transform3D &block_transform,
		const AABB &area_world,
		StdVector<Transform3D> &out
) {
	for (const Transform3f &local : local_transforms) {
		const Transform3D t = block_transform * to_transform3(local);
		if (area_world.has_point(t.origin)) {
			out.push_back(t);
		}
	}
}

AABB get_instance_block_world_aabb(
		const Vector3i grid_position,
		const int block_size,
		const Transform3D &parent_transform
) {
	const Transform3D block_transform = parent_transform * Transform3D(Basis(), Vector3(grid_position * block_size));
	return block_transform.xform(AABB(Vector3(), Vector3(block_size, block_size, block_size)));
}

bool is_instance_block_pending_in_area(
		const bool awaiting_result,
		const Vector3i grid_position,
		const int block_size,
		const Transform3D &parent_transform,
		const AABB &area_world
) {
	return awaiting_result &&
			get_instance_block_world_aabb(grid_position, block_size, parent_transform).intersects(area_world);
}

} // namespace zylann::voxel
