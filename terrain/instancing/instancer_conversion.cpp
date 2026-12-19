#include "instancer_conversion.h"

namespace zylann::voxel {

Ref<MultiMesh> get_multimesh_for_node_conversion(const Ref<MultiMesh> &src, const Ref<Mesh> &mesh, bool duplicate) {
	Ref<MultiMesh> multimesh;
	if (duplicate) {
		Ref<MultiMesh> multimesh_copy = src->duplicate();
		multimesh_copy->set_mesh(mesh);
		multimesh = multimesh_copy;
	} else {
		multimesh = src;
	}
	return multimesh;
}

} // namespace zylann::voxel
