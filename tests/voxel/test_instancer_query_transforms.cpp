#include "test_instancer_query_transforms.h"
#ifdef VOXEL_ENABLE_INSTANCER
#include "../../terrain/instancing/instance_transform_query.h"
#include "../../terrain/instancing/multimesh_instance_decode.h"
#include "../../util/testing/test_macros.h"

namespace zylann::voxel::tests {

namespace {

// Appends one instance to `buffer` as a 3x4 row-major identity-basis transform with the given origin.
void push_instance(PackedFloat32Array &buffer, const Vector3 &origin) {
	const float values[12] = { 1, 0, 0, origin.x, 0, 1, 0, origin.y, 0, 0, 1, origin.z };
	for (float v : values) {
		buffer.push_back(v);
	}
}

} // namespace

// Requirements: returned transforms are world-space: the block transform is composed with the local one
void test_multimesh_query_applies_block_transform() {
	PackedFloat32Array buffer;
	// Local transform: scale 2 on X, origin (1, 2, 3)
	const float values[12] = { 2, 0, 0, 1, 0, 1, 0, 2, 0, 0, 1, 3 };
	for (float v : values) {
		buffer.push_back(v);
	}

	StdVector<Transform3f> local;
	decode_multimesh_instance_transforms(buffer, 12, 1, local);

	const Transform3D block_transform(Basis(), Vector3(100, 0, 0));
	const AABB area(Vector3(-1000, -1000, -1000), Vector3(2000, 2000, 2000));
	StdVector<Transform3D> out;
	append_world_transforms_in_area(local, block_transform, area, out);

	ZN_TEST_ASSERT(out.size() == 1);
	ZN_TEST_ASSERT(out[0].origin.is_equal_approx(Vector3(101, 2, 3)));
	ZN_TEST_ASSERT(out[0].basis.get_column(0).is_equal_approx(Vector3(2, 0, 0)));
	ZN_TEST_ASSERT(out[0].basis.get_column(1).is_equal_approx(Vector3(0, 1, 0)));
}

// Requirements: only instances whose world origin is inside the area are returned, boundary included, in input order
void test_multimesh_query_area_filter() {
	PackedFloat32Array buffer;
	push_instance(buffer, Vector3(0, 0, 0)); // min corner: inside
	push_instance(buffer, Vector3(10, 10, 10)); // max corner: inside
	push_instance(buffer, Vector3(5, 5, 5)); // interior: inside
	push_instance(buffer, Vector3(-0.5f, 5, 5)); // outside on X
	push_instance(buffer, Vector3(5, 10.5f, 5)); // outside on Y
	push_instance(buffer, Vector3(5, 5, 11)); // outside on Z

	StdVector<Transform3f> local;
	decode_multimesh_instance_transforms(buffer, 12, 6, local);

	const AABB area(Vector3(0, 0, 0), Vector3(10, 10, 10));
	StdVector<Transform3D> out;
	append_world_transforms_in_area(local, Transform3D(), area, out);

	ZN_TEST_ASSERT(out.size() == 3);
	ZN_TEST_ASSERT(out[0].origin.is_equal_approx(Vector3(0, 0, 0)));
	ZN_TEST_ASSERT(out[1].origin.is_equal_approx(Vector3(10, 10, 10)));
	ZN_TEST_ASSERT(out[2].origin.is_equal_approx(Vector3(5, 5, 5)));
}

// Requirements: a block awaiting its result is pending only for areas its box overlaps; a shared face does not count
void test_instancer_pending_block_in_area() {
	const Transform3D parent;
	const Vector3i grid_position(1, 0, -1); // With size 128: x in [128, 256], y in [0, 128], z in [-128, 0]

	const AABB inside(Vector3(130, 0, -100), Vector3(32, 64, 32));
	ZN_TEST_ASSERT(is_instance_block_pending_in_area(true, grid_position, 128, parent, inside));
	ZN_TEST_ASSERT(!is_instance_block_pending_in_area(false, grid_position, 128, parent, inside));

	// A tile starting exactly where the block ends belongs to the next block
	const AABB touching(Vector3(256, 0, -100), Vector3(32, 64, 32));
	ZN_TEST_ASSERT(!is_instance_block_pending_in_area(true, grid_position, 128, parent, touching));

	const AABB above(Vector3(130, 200, -100), Vector3(32, 64, 32));
	ZN_TEST_ASSERT(!is_instance_block_pending_in_area(true, grid_position, 128, parent, above));
}

// Requirements: the block box follows the block size of its LOD and the transform of the terrain
void test_instancer_pending_block_in_area_transform() {
	const Vector3i grid_position(1, 0, 0);
	const AABB area(Vector3(40, 0, 0), Vector3(8, 8, 8));

	// Size 32: x in [32, 64]. Size 128: x in [128, 256].
	ZN_TEST_ASSERT(is_instance_block_pending_in_area(true, grid_position, 32, Transform3D(), area));
	ZN_TEST_ASSERT(!is_instance_block_pending_in_area(true, grid_position, 128, Transform3D(), area));

	const Transform3D moved(Basis(), Vector3(-100, 0, 0));
	ZN_TEST_ASSERT(is_instance_block_pending_in_area(true, grid_position, 128, moved, area));
}

} // namespace zylann::voxel::tests

#endif // VOXEL_ENABLE_INSTANCER
