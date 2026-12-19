#ifndef VOXEL_MULTIMESH_INSTANCE_DECODE_H
#define VOXEL_MULTIMESH_INSTANCE_DECODE_H

#include "../../util/containers/std_vector.h"
#include "../../util/godot/classes/multimesh.h"
#include "../../util/godot/core/packed_arrays.h"
#include "../../util/math/transform3f.h"

namespace zylann::voxel {

// Number of floats per instance in a MultiMesh buffer with TRANSFORM_3D: the 3x4 row-major transform (12 floats),
// followed by color (4 floats) when colors are used and custom data (4 floats) when custom data is used.
int get_multimesh_instance_stride_3d(bool use_colors, bool use_custom_data);

// Appends the local-space transforms of up to `count` instances read from a MultiMesh buffer laid out with `stride`
// floats per instance. Color and custom data floats are skipped. `count` is clamped to the number of whole instances
// the buffer holds.
void decode_multimesh_instance_transforms(
		const PackedFloat32Array &buffer,
		int stride,
		int count,
		StdVector<Transform3f> &out
);

// Appends the local-space transforms of the visible instances of a MultiMesh, read from its raw buffer. Unlike
// `MultiMesh::get_instance_transform`, this works with every renderer, including the dummy one. Returns false, and
// appends nothing, if the MultiMesh does not use TRANSFORM_3D.
bool decode_multimesh_transforms(const MultiMesh &multimesh, StdVector<Transform3f> &out);

} // namespace zylann::voxel

#endif // VOXEL_MULTIMESH_INSTANCE_DECODE_H
