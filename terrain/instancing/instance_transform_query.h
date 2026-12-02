#ifndef VOXEL_INSTANCE_TRANSFORM_QUERY_H
#define VOXEL_INSTANCE_TRANSFORM_QUERY_H

#include "../../util/containers/std_vector.h"
#include "../../util/godot/core/aabb.h"
#include "../../util/godot/core/transform_3d.h"
#include "../../util/math/transform3f.h"

namespace zylann::voxel {

// Composes local-space instance transforms with `block_transform`, and appends the resulting world-space transforms
// whose origin lies inside `area_world` (boundary included). Transforms are appended in input order.
void append_world_transforms_in_area(
		const StdVector<Transform3f> &local_transforms,
		const Transform3D &block_transform,
		const AABB &area_world,
		StdVector<Transform3D> &out
);

} // namespace zylann::voxel

#endif // VOXEL_INSTANCE_TRANSFORM_QUERY_H
