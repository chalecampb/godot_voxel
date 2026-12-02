#include "test_instancer_conversion.h"
#ifdef VOXEL_ENABLE_INSTANCER
#include "../../terrain/instancing/instancer_conversion.h"
#include "../../util/godot/classes/box_mesh.h"
#include "../../util/testing/test_macros.h"

namespace zylann::voxel::tests {

namespace {

Ref<MultiMesh> make_source_multimesh(const Ref<Mesh> &mesh) {
	Ref<MultiMesh> mm;
	mm.instantiate();
	mm->set_transform_format(MultiMesh::TRANSFORM_3D);
	mm->set_mesh(mesh);
	mm->set_instance_count(3);
	return mm;
}

} // namespace

// Requirements: converting an instancer to nodes with `NODE_CONVERSION_DUPLICATE_MULTIMESHES` must give the node a
// usable copy of the block's MultiMesh, using the (possibly duplicated) mesh, without touching the source.
void test_instancer_conversion_duplicates_multimesh() {
	Ref<BoxMesh> src_mesh;
	src_mesh.instantiate();
	Ref<BoxMesh> node_mesh;
	node_mesh.instantiate();
	Ref<MultiMesh> src = make_source_multimesh(src_mesh);

	const Ref<MultiMesh> result = get_multimesh_for_node_conversion(src, node_mesh, true);

	ZN_TEST_ASSERT(result.is_valid());
	ZN_TEST_ASSERT(result != src);
	ZN_TEST_ASSERT(result->get_mesh().ptr() == node_mesh.ptr());
	ZN_TEST_ASSERT(result->get_instance_count() == 3);
	// The source is left alone
	ZN_TEST_ASSERT(src->get_mesh().ptr() == src_mesh.ptr());
}

void test_instancer_conversion_shares_multimesh() {
	Ref<BoxMesh> src_mesh;
	src_mesh.instantiate();
	Ref<MultiMesh> src = make_source_multimesh(src_mesh);

	const Ref<MultiMesh> result = get_multimesh_for_node_conversion(src, src_mesh, false);

	ZN_TEST_ASSERT(result == src);
}

} // namespace zylann::voxel::tests

#endif // VOXEL_ENABLE_INSTANCER
