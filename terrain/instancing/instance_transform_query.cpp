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

} // namespace zylann::voxel
