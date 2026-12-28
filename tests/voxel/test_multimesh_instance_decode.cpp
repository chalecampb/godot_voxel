#include "test_multimesh_instance_decode.h"
#ifdef VOXEL_ENABLE_INSTANCER
#include "../../terrain/instancing/multimesh_instance_decode.h"
#include "../../util/testing/test_macros.h"

namespace zylann::voxel::tests {

namespace {

// Appends one instance to `buffer` as a 3x4 row-major identity-basis transform with the given origin, followed by
// `extra_floats` values (color and/or custom data) set to `extra_value`.
void push_instance(PackedFloat32Array &buffer, const Vector3 &origin, int extra_floats, float extra_value) {
	const float values[12] = { 1, 0, 0, origin.x, 0, 1, 0, origin.y, 0, 0, 1, origin.z };
	for (float v : values) {
		buffer.push_back(v);
	}
	for (int i = 0; i < extra_floats; ++i) {
		buffer.push_back(extra_value);
	}
}

} // namespace

// Requirements: the stride is 12 floats plus 4 for color and 4 for custom data when each is enabled
void test_multimesh_instance_stride() {
	ZN_TEST_ASSERT(get_multimesh_instance_stride_3d(false, false) == 12);
	ZN_TEST_ASSERT(get_multimesh_instance_stride_3d(true, false) == 16);
	ZN_TEST_ASSERT(get_multimesh_instance_stride_3d(false, true) == 16);
	ZN_TEST_ASSERT(get_multimesh_instance_stride_3d(true, true) == 20);
}

// Requirements: instances are decoded in buffer order from a plain transform buffer, as local transforms
void test_multimesh_decode_plain_stride() {
	PackedFloat32Array buffer;
	// Local transform: scale 2 on X, origin (1, 2, 3)
	const float values[12] = { 2, 0, 0, 1, 0, 1, 0, 2, 0, 0, 1, 3 };
	for (float v : values) {
		buffer.push_back(v);
	}
	push_instance(buffer, Vector3(-4, 5, 6), 0, 0.0f);

	StdVector<Transform3f> out;
	decode_multimesh_instance_transforms(buffer, 12, 2, out);

	ZN_TEST_ASSERT(out.size() == 2);
	ZN_TEST_ASSERT(math::is_equal_approx(out[0].origin, Vector3f(1, 2, 3)));
	ZN_TEST_ASSERT(math::is_equal_approx(out[0].basis.rows[0], Vector3f(2, 0, 0)));
	ZN_TEST_ASSERT(math::is_equal_approx(out[0].basis.rows[1], Vector3f(0, 1, 0)));
	ZN_TEST_ASSERT(math::is_equal_approx(out[1].origin, Vector3f(-4, 5, 6)));
}

// Requirements: color and custom data floats are skipped, not read as transform data
void test_multimesh_decode_skips_color_and_custom_data() {
	const int stride = get_multimesh_instance_stride_3d(true, true);
	ZN_TEST_ASSERT(stride == 20);

	PackedFloat32Array buffer;
	// The extra values are a sentinel that would corrupt the origins if they were read as transform data
	push_instance(buffer, Vector3(7, 8, 9), 8, 99.0f);
	push_instance(buffer, Vector3(10, 11, 12), 8, 99.0f);

	StdVector<Transform3f> out;
	decode_multimesh_instance_transforms(buffer, stride, 2, out);

	ZN_TEST_ASSERT(out.size() == 2);
	ZN_TEST_ASSERT(math::is_equal_approx(out[0].origin, Vector3f(7, 8, 9)));
	ZN_TEST_ASSERT(math::is_equal_approx(out[1].origin, Vector3f(10, 11, 12)));
}

// Requirements: with a 16-float stride (color only), every instance origin is read from its own first 12 floats,
// including instances after the first, so the sentinel color floats never shift the decode
void test_multimesh_decode_stride_16_sentinel() {
	const int stride = get_multimesh_instance_stride_3d(true, false);
	ZN_TEST_ASSERT(stride == 16);

	PackedFloat32Array buffer;
	push_instance(buffer, Vector3(1, 2, 3), 4, 99.0f);
	push_instance(buffer, Vector3(4, 5, 6), 4, 99.0f);
	push_instance(buffer, Vector3(7, 8, 9), 4, 99.0f);

	StdVector<Transform3f> out;
	decode_multimesh_instance_transforms(buffer, stride, 3, out);

	ZN_TEST_ASSERT(out.size() == 3);
	ZN_TEST_ASSERT(math::is_equal_approx(out[0].origin, Vector3f(1, 2, 3)));
	ZN_TEST_ASSERT(math::is_equal_approx(out[1].origin, Vector3f(4, 5, 6)));
	ZN_TEST_ASSERT(math::is_equal_approx(out[2].origin, Vector3f(7, 8, 9)));
}

// Requirements: empty input yields no transforms and does not read the buffer
void test_multimesh_decode_empty_input() {
	StdVector<Transform3f> out;

	decode_multimesh_instance_transforms(PackedFloat32Array(), 12, 0, out);
	ZN_TEST_ASSERT(out.size() == 0);

	PackedFloat32Array buffer;
	push_instance(buffer, Vector3(1, 1, 1), 0, 0.0f);
	decode_multimesh_instance_transforms(buffer, 12, 0, out);
	ZN_TEST_ASSERT(out.size() == 0);
}

// Requirements: a count larger than the buffer must not read past its end, and a trailing partial instance is ignored
void test_multimesh_decode_clamps_count_to_buffer() {
	PackedFloat32Array buffer;
	push_instance(buffer, Vector3(1, 0, 0), 0, 0.0f);
	push_instance(buffer, Vector3(2, 0, 0), 0, 0.0f);
	// Trailing partial instance: must be ignored
	buffer.push_back(1.0f);
	buffer.push_back(2.0f);

	StdVector<Transform3f> out;
	decode_multimesh_instance_transforms(buffer, 12, 10, out);

	ZN_TEST_ASSERT(out.size() == 2);
	ZN_TEST_ASSERT(math::is_equal_approx(out[1].origin, Vector3f(2, 0, 0)));
}

} // namespace zylann::voxel::tests

#endif // VOXEL_ENABLE_INSTANCER
