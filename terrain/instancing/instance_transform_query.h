#ifndef VOXEL_INSTANCE_TRANSFORM_QUERY_H
#define VOXEL_INSTANCE_TRANSFORM_QUERY_H

#include "../../util/containers/std_vector.h"
#include "../../util/godot/core/aabb.h"
#include "../../util/godot/core/transform_3d.h"
#include "../../util/math/transform3f.h"
#include "../../util/math/vector3i.h"

namespace zylann::voxel {

// Composes local-space instance transforms with `block_transform`, and appends the resulting world-space transforms
// whose origin lies inside `area_world` (boundary included). Transforms are appended in input order.
void append_world_transforms_in_area(
		const StdVector<Transform3f> &local_transforms,
		const Transform3D &block_transform,
		const AABB &area_world,
		StdVector<Transform3D> &out
);

// World-space box of the instance block at `grid_position`, for blocks `block_size` voxels wide.
AABB get_instance_block_world_aabb(
		const Vector3i grid_position,
		const int block_size,
		const Transform3D &parent_transform
);

// True if the block still awaits its instances and its box overlaps `area_world` (a shared face does not count).
bool is_instance_block_pending_in_area(
		const bool awaiting_result,
		const Vector3i grid_position,
		const int block_size,
		const Transform3D &parent_transform,
		const AABB &area_world
);

} // namespace zylann::voxel

#endif // VOXEL_INSTANCE_TRANSFORM_QUERY_H
