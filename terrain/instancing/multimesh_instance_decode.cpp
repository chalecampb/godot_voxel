#include "multimesh_instance_decode.h"
#include "../../util/errors.h"
#include "../../util/godot/classes/rendering_server.h"
#include "../../util/math/funcs.h"

namespace zylann::voxel {

int get_multimesh_instance_stride_3d(const bool use_colors, const bool use_custom_data) {
	return 12 + (use_colors ? 4 : 0) + (use_custom_data ? 4 : 0);
}

void decode_multimesh_instance_transforms(
		const PackedFloat32Array &buffer,
		const int stride,
		int count,
		StdVector<Transform3f> &out
) {
	ZN_ASSERT_RETURN(stride >= 12);

	// Only whole instances are readable
	const int available = static_cast<int>(buffer.size() / stride);
	count = math::min(count, available);
	if (count <= 0) {
		return;
	}

	const float *r = buffer.ptr();
	for (int i = 0; i < count; ++i) {
		const float *p = r + i * stride;
		Transform3f t;
		t.basis.rows[0] = Vector3f(p[0], p[1], p[2]);
		t.basis.rows[1] = Vector3f(p[4], p[5], p[6]);
		t.basis.rows[2] = Vector3f(p[8], p[9], p[10]);
		t.origin = Vector3f(p[3], p[7], p[11]);
		out.push_back(t);
	}
}

bool decode_multimesh_transforms(const MultiMesh &multimesh, StdVector<Transform3f> &out) {
	if (multimesh.get_transform_format() != MultiMesh::TRANSFORM_3D) {
		return false;
	}
	const int stride = get_multimesh_instance_stride_3d(multimesh.is_using_colors(), multimesh.is_using_custom_data());

	const PackedFloat32Array buffer = RenderingServer::get_singleton()->multimesh_get_buffer(multimesh.get_rid());
	// Whole instances held by the buffer
	int count = static_cast<int>(buffer.size()) / stride;
	if (multimesh.get_instance_count() > 0) {
		// Renderers that track instances: instances are removed by hiding the tail
		count = math::min(count, zylann::godot::get_visible_instance_count(multimesh));
	}
	// Otherwise the dummy renderer does not track instance counts, the buffer is all there is.

	decode_multimesh_instance_transforms(buffer, stride, count, out);
	return true;
}

} // namespace zylann::voxel
