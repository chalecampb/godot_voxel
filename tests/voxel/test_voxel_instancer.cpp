#include "test_voxel_instancer.h"
#include "../../generators/voxel_generator.h"
#include "../../streams/instance_data.h"
#include "../../terrain/instancing/voxel_instance_generator.h"
#include "../../util/godot/classes/array_mesh.h"
#include "../../util/godot/classes/fast_noise_lite.h"
#include "../../util/godot/core/packed_arrays.h"
#include "../../util/math/conv.h"
#include "../../util/testing/test_macros.h"

namespace zylann::voxel::tests {

void test_instance_data_serialization() {
	struct L {
		static InstanceBlockData::InstanceData create_instance(
				const float x,
				const float y,
				const float z,
				const float rotx,
				const float roty,
				const float rotz,
				const float scale
		) {
			InstanceBlockData::InstanceData d;
			d.transform = to_transform3f(Transform3D(
					Basis().rotated(Vector3(rotx, roty, rotz)).scaled(Vector3(scale, scale, scale)), Vector3(x, y, z)
			));
			return d;
		}
	};

	// Create some example data
	InstanceBlockData src_data;
	{
		src_data.position_range = 30;
		{
			InstanceBlockData::LayerData layer;
			layer.id = 1;
			layer.scale_min = 1.f;
			layer.scale_max = 1.f;
			layer.instances.push_back(L::create_instance(0, 0, 0, 0, 0, 0, 1));
			layer.instances.push_back(L::create_instance(10, 0, 0, 3.14, 0, 0, 1));
			layer.instances.push_back(L::create_instance(0, 20, 0, 0, 3.14, 0, 1));
			layer.instances.push_back(L::create_instance(0, 0, 30, 0, 0, 3.14, 1));
			src_data.layers.push_back(layer);
		}
		{
			InstanceBlockData::LayerData layer;
			layer.id = 2;
			layer.scale_min = 1.f;
			layer.scale_max = 4.f;
			layer.instances.push_back(L::create_instance(0, 1, 0, 0, 0, 0, 1));
			layer.instances.push_back(L::create_instance(20, 1, 0, -2.14, 0, 0, 2));
			layer.instances.push_back(L::create_instance(0, 20, 0, 0, -2.14, 0, 3));
			layer.instances.push_back(L::create_instance(0, 1, 20, -1, 0, 2.14, 4));
			src_data.layers.push_back(layer);
		}
	}

	StdVector<uint8_t> serialized_data;

	ZN_TEST_ASSERT(serialize_instance_block_data(src_data, serialized_data));

	InstanceBlockData dst_data;
	ZN_TEST_ASSERT(deserialize_instance_block_data(dst_data, to_span_const(serialized_data)));

	// Compare blocks
	ZN_TEST_ASSERT(src_data.layers.size() == dst_data.layers.size());
	ZN_TEST_ASSERT(dst_data.position_range >= 0.f);
	ZN_TEST_ASSERT(dst_data.position_range == src_data.position_range);

	const float distance_error = math::max(src_data.position_range, InstanceBlockData::POSITION_RANGE_MINIMUM) /
			float(InstanceBlockData::POSITION_RESOLUTION);

	// Compare layers
	for (unsigned int layer_index = 0; layer_index < dst_data.layers.size(); ++layer_index) {
		const InstanceBlockData::LayerData &src_layer = src_data.layers[layer_index];
		const InstanceBlockData::LayerData &dst_layer = dst_data.layers[layer_index];

		ZN_TEST_ASSERT(src_layer.id == dst_layer.id);
		if (src_layer.scale_max - src_layer.scale_min < InstanceBlockData::SIMPLE_11B_V1_SCALE_RANGE_MINIMUM) {
			ZN_TEST_ASSERT(src_layer.scale_min == dst_layer.scale_min);
		} else {
			ZN_TEST_ASSERT(src_layer.scale_min == dst_layer.scale_min);
			ZN_TEST_ASSERT(src_layer.scale_max == dst_layer.scale_max);
		}
		ZN_TEST_ASSERT(src_layer.instances.size() == dst_layer.instances.size());

		const float scale_error =
				math::max(
						src_layer.scale_max - src_layer.scale_min, InstanceBlockData::SIMPLE_11B_V1_SCALE_RANGE_MINIMUM
				) /
				float(InstanceBlockData::SIMPLE_11B_V1_SCALE_RESOLUTION);

		const float rotation_error = 2.f / float(InstanceBlockData::SIMPLE_11B_V1_QUAT_RESOLUTION);

		// Compare instances
		for (unsigned int instance_index = 0; instance_index < src_layer.instances.size(); ++instance_index) {
			const InstanceBlockData::InstanceData &src_instance = src_layer.instances[instance_index];
			const InstanceBlockData::InstanceData &dst_instance = dst_layer.instances[instance_index];

			ZN_TEST_ASSERT(
					math::distance(src_instance.transform.origin, dst_instance.transform.origin) <= distance_error
			);

			const Basis src_basis = to_basis3(src_instance.transform.basis);
			const Basis dst_basis = to_basis3(dst_instance.transform.basis);

			const Vector3 src_scale = src_basis.get_scale();
			const Vector3 dst_scale = src_basis.get_scale();
			ZN_TEST_ASSERT(src_scale.distance_to(dst_scale) <= scale_error);

			// Had to normalize here because Godot doesn't want to give you a Quat if the basis is scaled (even
			// uniformly)
			const Quaternion src_rot = src_basis.orthonormalized().get_quaternion();
			const Quaternion dst_rot = dst_basis.orthonormalized().get_quaternion();
			const float rot_dx = Math::abs(src_rot.x - dst_rot.x);
			const float rot_dy = Math::abs(src_rot.y - dst_rot.y);
			const float rot_dz = Math::abs(src_rot.z - dst_rot.z);
			const float rot_dw = Math::abs(src_rot.w - dst_rot.w);
			ZN_TEST_ASSERT(rot_dx <= rotation_error);
			ZN_TEST_ASSERT(rot_dy <= rotation_error);
			ZN_TEST_ASSERT(rot_dz <= rotation_error);
			ZN_TEST_ASSERT(rot_dw <= rotation_error);
		}
	}
}

void test_instance_generator_material_filter_issue774() {
	struct Attrib {
		uint32_t packed_indices;
		uint32_t packed_weights;

		static uint32_t unorm_to_u8(float v) {
			return static_cast<uint32_t>(v * 255.f);
		}

		static Attrib make(
				const uint32_t i0,
				const uint32_t i1,
				const uint32_t i2,
				const uint32_t i3,
				const float w0,
				const float w1,
				const float w2,
				const float w3
		) {
			Attrib a;
			a.packed_indices = i0 | (i1 << 8) | (i2 << 16) | (i3 << 24);
			const uint32_t wi0 = unorm_to_u8(w0);
			const uint32_t wi1 = unorm_to_u8(w1);
			const uint32_t wi2 = unorm_to_u8(w2);
			const uint32_t wi3 = unorm_to_u8(w3);
			a.packed_weights = wi0 | (wi1 << 8) | (wi2 << 16) | (wi3 << 24);
			return a;
		}
	};

	Array mesh_arrays;
	{
		//    o
		//   /|   Z
		//  / |   |
		// o--o   o--X

		PackedVector3Array vertices;
		vertices.push_back(Vector3(0, 0, 0));
		vertices.push_back(Vector3(1, 0, 0));
		vertices.push_back(Vector3(1, 0, 1));

		PackedVector3Array normals;
		normals.push_back(Vector3(0, 1, 0));
		normals.push_back(Vector3(0, 1, 0));
		normals.push_back(Vector3(0, 1, 1));

		PackedInt32Array indices;
		indices.push_back(0);
		indices.push_back(1);
		indices.push_back(2);

		StdVector<Attrib> attribs;
		attribs.push_back(Attrib::make(0, 1, 2, 3, 1.f, 0.f, 0.f, 0.f));
		attribs.push_back(Attrib::make(0, 1, 2, 3, 0.f, 1.f, 0.f, 0.f));
		attribs.push_back(Attrib::make(0, 1, 2, 3, 0.f, 1.f, 0.f, 0.f));
		PackedFloat32Array custom1;
		custom1.resize(2 * attribs.size());
		Span<const float> attribs_f = to_span(attribs).reinterpret_cast_to<const float>();
		zylann::godot::copy_to(custom1, attribs_f);

		mesh_arrays.resize(ArrayMesh::ARRAY_MAX);
		mesh_arrays[ArrayMesh::ARRAY_VERTEX] = vertices;
		mesh_arrays[ArrayMesh::ARRAY_NORMAL] = normals;
		mesh_arrays[ArrayMesh::ARRAY_CUSTOM1] = custom1;
		mesh_arrays[ArrayMesh::ARRAY_INDEX] = indices;
	}

	StdVector<Transform3f> transforms;

	Ref<VoxelInstanceGenerator> generator;
	generator.instantiate();
	generator->set_emit_mode(VoxelInstanceGenerator::EMIT_FROM_FACES);
	generator->set_density(5.f);
	generator->set_voxel_material_filter_enabled(true);
	generator->set_voxel_material_filter_mask(1 << 0);
	generator->set_voxel_material_filter_threshold(0.f);
	generator->generate_transforms(
			transforms,
			Vector3i(0, 0, 0),
			0,
			0,
			mesh_arrays,
			-1,
			-1,
			UP_MODE_POSITIVE_Y,
			0xff,
			16.f,
			Ref<VoxelGenerator>()
	);

	ZN_TEST_ASSERT(transforms.size() > 0);
}

namespace {
namespace max_slope_noise {

constexpr int QUADS = 16;
constexpr float PLANE_SLOPE_DEGREES = 40.f;
constexpr float LIMIT_DEGREES = 35.f;
constexpr float NOISE_DEGREES = 50.f;
// With the plane above, a candidate is kept when `PLANE_SLOPE_DEGREES <= LIMIT_DEGREES + NOISE_DEGREES * noise`
constexpr float KEEP_NOISE_THRESHOLD = (PLANE_SLOPE_DEGREES - LIMIT_DEGREES) / NOISE_DEGREES;

// Plane of constant slope, tilted around the Z axis, with a constant normal
Array make_plane(const float slope_degrees) {
	const float slope = Math::deg_to_rad(slope_degrees);
	const Vector3 normal(Math::sin(slope), Math::cos(slope), 0.f);
	const int stride = QUADS + 1;

	PackedVector3Array vertices;
	PackedVector3Array normals;
	vertices.resize(stride * stride);
	normals.resize(stride * stride);
	for (int z = 0; z < stride; ++z) {
		for (int x = 0; x < stride; ++x) {
			vertices.set(z * stride + x, Vector3(x, -float(x) * Math::tan(slope), z));
			normals.set(z * stride + x, normal);
		}
	}
	PackedInt32Array indices;
	for (int z = 0; z < QUADS; ++z) {
		for (int x = 0; x < QUADS; ++x) {
			const int a = z * stride + x;
			const int b = a + 1;
			const int c = a + stride;
			const int d = c + 1;
			indices.push_back(a);
			indices.push_back(b);
			indices.push_back(c);
			indices.push_back(b);
			indices.push_back(d);
			indices.push_back(c);
		}
	}
	Array arrays;
	arrays.resize(ArrayMesh::ARRAY_MAX);
	arrays[ArrayMesh::ARRAY_VERTEX] = vertices;
	arrays[ArrayMesh::ARRAY_NORMAL] = normals;
	arrays[ArrayMesh::ARRAY_INDEX] = indices;
	return arrays;
}

// Height field whose slope varies between 0 and about 50 degrees along X
Array make_wavy_surface() {
	const int stride = QUADS + 1;
	PackedVector3Array vertices;
	PackedVector3Array normals;
	vertices.resize(stride * stride);
	normals.resize(stride * stride);
	for (int z = 0; z < stride; ++z) {
		for (int x = 0; x < stride; ++x) {
			const float h = 2.5f * Math::sin(0.5f * x) + 0.3f * z;
			const float dhdx = 1.25f * Math::cos(0.5f * x);
			vertices.set(z * stride + x, Vector3(x, h, z));
			normals.set(z * stride + x, Vector3(-dhdx, 1.f, -0.3f).normalized());
		}
	}
	PackedInt32Array indices;
	for (int z = 0; z < QUADS; ++z) {
		for (int x = 0; x < QUADS; ++x) {
			const int a = z * stride + x;
			indices.push_back(a);
			indices.push_back(a + 1);
			indices.push_back(a + stride);
			indices.push_back(a + 1);
			indices.push_back(a + stride + 1);
			indices.push_back(a + stride);
		}
	}
	Array arrays;
	arrays.resize(ArrayMesh::ARRAY_MAX);
	arrays[ArrayMesh::ARRAY_VERTEX] = vertices;
	arrays[ArrayMesh::ARRAY_NORMAL] = normals;
	arrays[ArrayMesh::ARRAY_INDEX] = indices;
	return arrays;
}

Ref<FastNoiseLite> make_noise() {
	Ref<FastNoiseLite> noise;
	noise.instantiate();
	noise->set_seed(11);
	noise->set_frequency(0.15f);
	return noise;
}

Ref<VoxelInstanceGenerator> make_generator(const float max_slope_degrees, const float falloff_degrees) {
	Ref<VoxelInstanceGenerator> generator;
	generator.instantiate();
	generator->set_emit_mode(VoxelInstanceGenerator::EMIT_FROM_FACES);
	generator->set_density(4.f);
	generator->set_noise_dimension(VoxelInstanceGenerator::DIMENSION_2D);
	generator->set_max_slope_degrees(max_slope_degrees);
	generator->set_max_slope_falloff_degrees(falloff_degrees);
	return generator;
}

// Properties are accessed by name so the tests also verify what scripts and resources see
void set_slope_noise(VoxelInstanceGenerator &generator, Ref<FastNoiseLite> noise, const float degrees) {
	generator.set(StringName("max_slope_noise"), noise);
	generator.set(StringName("max_slope_noise_degrees"), degrees);
}

StdVector<Transform3f> generate(
		VoxelInstanceGenerator &generator,
		const Array &arrays,
		const Vector3i grid_position,
		const int lod_index,
		const float block_size
) {
	StdVector<Transform3f> transforms;
	generator.generate_transforms(
			transforms,
			grid_position,
			lod_index,
			1,
			arrays,
			-1,
			-1,
			UP_MODE_POSITIVE_Y,
			0xff,
			block_size,
			Ref<VoxelGenerator>()
	);
	return transforms;
}

bool same_bits(const Transform3f &a, const Transform3f &b) {
	return memcmp(&a, &b, sizeof(Transform3f)) == 0;
}

bool same_set(const StdVector<Transform3f> &a, const StdVector<Transform3f> &b) {
	if (a.size() != b.size()) {
		return false;
	}
	for (size_t i = 0; i < a.size(); ++i) {
		if (!same_bits(a[i], b[i])) {
			return false;
		}
	}
	return true;
}

bool contains_origin(const StdVector<Transform3f> &transforms, const Transform3f &t) {
	for (const Transform3f &other : transforms) {
		if (memcmp(&other.origin, &t.origin, sizeof(Vector3f)) == 0) {
			return true;
		}
	}
	return false;
}

float noise_at_world(
		const FastNoiseLite &noise,
		const Transform3f &t,
		const Vector3i grid_position,
		const float block_size
) {
	const Vector3 world = to_vec3(t.origin) + Vector3(grid_position) * block_size;
	return math::clamp(float(noise.get_noise_2d(world.x, world.z)), -1.f, 1.f);
}

// Checks, for one block of the plane, that the kept candidates are exactly those whose world-space noise value lets
// the shifted limit through. Returns the numbers of candidates and kept instances.
void check_hard_limit_matches_world_noise(
		const Vector3i grid_position,
		const int lod_index,
		const float block_size,
		unsigned int &out_candidate_count,
		unsigned int &out_kept_count
) {
	const Array plane = make_plane(PLANE_SLOPE_DEGREES);
	Ref<FastNoiseLite> noise = make_noise();

	// Candidate positions do not depend on the slope filter
	Ref<VoxelInstanceGenerator> all_generator = make_generator(180.f, 0.f);
	const StdVector<Transform3f> candidates = generate(**all_generator, plane, grid_position, lod_index, block_size);

	Ref<VoxelInstanceGenerator> generator = make_generator(LIMIT_DEGREES, 0.f);
	set_slope_noise(**generator, noise, NOISE_DEGREES);
	const StdVector<Transform3f> kept = generate(**generator, plane, grid_position, lod_index, block_size);

	unsigned int checked = 0;
	for (const Transform3f &t : candidates) {
		const float n = noise_at_world(**noise, t, grid_position, block_size);
		if (Math::abs(n - KEEP_NOISE_THRESHOLD) < 1e-3f) {
			continue;
		}
		++checked;
		ZN_TEST_ASSERT(contains_origin(kept, t) == (n > KEEP_NOISE_THRESHOLD));
	}
	ZN_TEST_ASSERT(checked > 200);
	for (const Transform3f &t : kept) {
		ZN_TEST_ASSERT(contains_origin(candidates, t));
	}
	out_candidate_count = candidates.size();
	out_kept_count = kept.size();
}

} // namespace max_slope_noise
} // namespace

// Requirements: WRLD-12
void test_instance_generator_max_slope_noise_default_is_inert() {
	using namespace max_slope_noise;

	// The properties exist, and default to no noise
	{
		Ref<VoxelInstanceGenerator> generator = make_generator(30.f, 10.f);
		const Variant degrees = generator->get(StringName("max_slope_noise_degrees"));
		ZN_TEST_ASSERT(degrees.get_type() == Variant::FLOAT);
		ZN_TEST_ASSERT(float(degrees) == 0.f);
		const Variant noise = generator->get(StringName("max_slope_noise"));
		ZN_TEST_ASSERT(noise.get_type() == Variant::NIL || Ref<Resource>(noise).is_null());
	}

	const Array surface = make_wavy_surface();

	Ref<VoxelInstanceGenerator> untouched = make_generator(30.f, 10.f);
	const StdVector<Transform3f> reference = generate(**untouched, surface, Vector3i(1, 0, 2), 0, 16.f);
	ZN_TEST_ASSERT(reference.size() > 100);

	// Noise assigned but zero amount: identical, bit for bit
	{
		Ref<VoxelInstanceGenerator> generator = make_generator(30.f, 10.f);
		set_slope_noise(**generator, make_noise(), 0.f);
		ZN_TEST_ASSERT(same_set(reference, generate(**generator, surface, Vector3i(1, 0, 2), 0, 16.f)));
	}
	// Amount without noise: identical, bit for bit
	{
		Ref<VoxelInstanceGenerator> generator = make_generator(30.f, 10.f);
		set_slope_noise(**generator, Ref<FastNoiseLite>(), 20.f);
		ZN_TEST_ASSERT(same_set(reference, generate(**generator, surface, Vector3i(1, 0, 2), 0, 16.f)));
	}
	// Both set: the result differs, so the comparisons above are meaningful
	{
		Ref<VoxelInstanceGenerator> generator = make_generator(30.f, 10.f);
		set_slope_noise(**generator, make_noise(), 20.f);
		ZN_TEST_ASSERT(!same_set(reference, generate(**generator, surface, Vector3i(1, 0, 2), 0, 16.f)));
	}
}

// Requirements: WRLD-12
void test_instance_generator_max_slope_noise_moves_the_limit() {
	using namespace max_slope_noise;

	unsigned int candidate_count = 0;
	unsigned int kept_count = 0;
	check_hard_limit_matches_world_noise(Vector3i(2, 0, 3), 0, 16.f, candidate_count, kept_count);
	// Neither everything nor nothing is kept: the limit really is patchy
	ZN_TEST_ASSERT(kept_count > candidate_count / 20);
	ZN_TEST_ASSERT(kept_count < candidate_count - candidate_count / 20);
}

// Requirements: WRLD-12
void test_instance_generator_max_slope_noise_is_world_space_across_blocks_and_lod() {
	using namespace max_slope_noise;

	// The same local mesh in two adjacent blocks: each follows the noise at its own world position, so a block does not
	// repeat the pattern of its neighbor, and the pattern is continuous where they meet
	unsigned int candidate_count = 0;
	unsigned int kept_count_a = 0;
	unsigned int kept_count_b = 0;
	check_hard_limit_matches_world_noise(Vector3i(0, 0, 0), 0, 16.f, candidate_count, kept_count_a);
	check_hard_limit_matches_world_noise(Vector3i(1, 0, 0), 0, 16.f, candidate_count, kept_count_b);

	{
		const Array plane = make_plane(PLANE_SLOPE_DEGREES);
		Ref<VoxelInstanceGenerator> generator = make_generator(LIMIT_DEGREES, 0.f);
		set_slope_noise(**generator, make_noise(), NOISE_DEGREES);
		const StdVector<Transform3f> a = generate(**generator, plane, Vector3i(0, 0, 0), 0, 16.f);
		const StdVector<Transform3f> b = generate(**generator, plane, Vector3i(1, 0, 0), 0, 16.f);
		ZN_TEST_ASSERT(!same_set(a, b));
	}

	// A coarser LOD has a larger world-space block size, and the same rule applies
	check_hard_limit_matches_world_noise(Vector3i(1, 0, 2), 1, 32.f, candidate_count, kept_count_a);
}

// Requirements: WRLD-12
void test_instance_generator_max_slope_noise_is_deterministic() {
	using namespace max_slope_noise;

	const Array surface = make_wavy_surface();
	Ref<VoxelInstanceGenerator> generator = make_generator(30.f, 10.f);
	set_slope_noise(**generator, make_noise(), 20.f);

	const StdVector<Transform3f> a = generate(**generator, surface, Vector3i(3, 1, -2), 0, 16.f);
	const StdVector<Transform3f> b = generate(**generator, surface, Vector3i(3, 1, -2), 0, 16.f);
	ZN_TEST_ASSERT(a.size() > 50);
	ZN_TEST_ASSERT(same_set(a, b));

	// A second generator with the same settings gives the same result
	Ref<VoxelInstanceGenerator> other = make_generator(30.f, 10.f);
	set_slope_noise(**other, make_noise(), 20.f);
	ZN_TEST_ASSERT(same_set(a, generate(**other, surface, Vector3i(3, 1, -2), 0, 16.f)));
}

// Requirements: WRLD-12
void test_instance_generator_max_slope_noise_with_falloff() {
	using namespace max_slope_noise;

	const float falloff = 10.f;
	const Array plane = make_plane(PLANE_SLOPE_DEGREES);
	const Vector3i grid_position(0, 0, 1);
	Ref<FastNoiseLite> noise = make_noise();

	Ref<VoxelInstanceGenerator> all_generator = make_generator(180.f, 0.f);
	const StdVector<Transform3f> candidates = generate(**all_generator, plane, grid_position, 0, 16.f);

	Ref<VoxelInstanceGenerator> generator = make_generator(LIMIT_DEGREES, falloff);
	set_slope_noise(**generator, noise, NOISE_DEGREES);
	const StdVector<Transform3f> kept = generate(**generator, plane, grid_position, 0, 16.f);

	// The shifted limit is `LIMIT_DEGREES + NOISE_DEGREES * n`, and density fades over `falloff` degrees below it
	const float always_keep_threshold = (PLANE_SLOPE_DEGREES + falloff - LIMIT_DEGREES) / NOISE_DEGREES;
	unsigned int band_count = 0;
	unsigned int band_kept_count = 0;
	for (const Transform3f &t : candidates) {
		const float n = noise_at_world(**noise, t, grid_position, 16.f);
		if (Math::abs(n - KEEP_NOISE_THRESHOLD) < 1e-3f || Math::abs(n - always_keep_threshold) < 1e-3f) {
			continue;
		}
		const bool is_kept = contains_origin(kept, t);
		if (n < KEEP_NOISE_THRESHOLD) {
			ZN_TEST_ASSERT(!is_kept);
		} else if (n > always_keep_threshold) {
			ZN_TEST_ASSERT(is_kept);
		} else {
			++band_count;
			band_kept_count += is_kept ? 1 : 0;
		}
	}
	// Inside the falloff band density is partial: some candidates are kept and some are not
	ZN_TEST_ASSERT(band_count > 20);
	ZN_TEST_ASSERT(band_kept_count > 0);
	ZN_TEST_ASSERT(band_kept_count < band_count);
}

// Requirements: WRLD-12
void test_instance_generator_max_slope_noise_properties_round_trip() {
	using namespace max_slope_noise;

	Ref<VoxelInstanceGenerator> generator = make_generator(30.f, 10.f);
	Ref<FastNoiseLite> noise = make_noise();

	generator->set(StringName("max_slope_noise_degrees"), -5.f);
	ZN_TEST_ASSERT(float(generator->get(StringName("max_slope_noise_degrees"))) == 0.f);
	generator->set(StringName("max_slope_noise_degrees"), 400.f);
	ZN_TEST_ASSERT(float(generator->get(StringName("max_slope_noise_degrees"))) == 90.f);

	set_slope_noise(**generator, noise, 12.5f);
	ZN_TEST_ASSERT(generator->get(StringName("max_slope_noise")).get_type() == Variant::OBJECT);

	// Resources are copied through their stored properties
	Ref<VoxelInstanceGenerator> copy = generator->duplicate();
	ZN_TEST_ASSERT(copy.is_valid());
	ZN_TEST_ASSERT(float(copy->get(StringName("max_slope_noise_degrees"))) == 12.5f);
	ZN_TEST_ASSERT(Ref<FastNoiseLite>(copy->get(StringName("max_slope_noise"))).is_valid());

	// Both properties are stored with the resource
	List<PropertyInfo> properties;
	generator->get_property_list(&properties);
	bool found_noise = false;
	bool found_degrees = false;
	for (const PropertyInfo &p : properties) {
		if (p.name == "max_slope_noise") {
			found_noise = (p.usage & PROPERTY_USAGE_STORAGE) != 0;
		} else if (p.name == "max_slope_noise_degrees") {
			found_degrees = (p.usage & PROPERTY_USAGE_STORAGE) != 0;
		}
	}
	ZN_TEST_ASSERT(found_noise);
	ZN_TEST_ASSERT(found_degrees);

#ifdef TOOLS_ENABLED
	// The amount is hidden in the inspector while there is no noise to apply it to
	{
		Ref<VoxelInstanceGenerator> without_noise = make_generator(30.f, 10.f);
		List<PropertyInfo> properties_without_noise;
		without_noise->get_property_list(&properties_without_noise);
		bool found = false;
		for (const PropertyInfo &p : properties_without_noise) {
			if (p.name == "max_slope_noise_degrees") {
				found = true;
				ZN_TEST_ASSERT((p.usage & PROPERTY_USAGE_EDITOR) == 0);
			}
		}
		ZN_TEST_ASSERT(found);
		for (const PropertyInfo &p : properties) {
			if (p.name == "max_slope_noise_degrees") {
				ZN_TEST_ASSERT((p.usage & PROPERTY_USAGE_EDITOR) != 0);
			}
		}
	}
#endif
}

namespace {
namespace min_height_noise {

constexpr int QUADS = 16;
constexpr float PLANE_HEIGHT = 6.f;
constexpr float MIN_HEIGHT = 5.f;
constexpr float NOISE_DISTANCE = 10.f;
// With the plane above, a candidate is kept when `PLANE_HEIGHT >= MIN_HEIGHT + NOISE_DISTANCE * noise`
constexpr float KEEP_NOISE_THRESHOLD = (PLANE_HEIGHT - MIN_HEIGHT) / NOISE_DISTANCE;

// Grid surface with the given height at each vertex
template <typename F>
Array make_surface(F height) {
	const int stride = QUADS + 1;
	PackedVector3Array vertices;
	PackedVector3Array normals;
	vertices.resize(stride * stride);
	normals.resize(stride * stride);
	for (int z = 0; z < stride; ++z) {
		for (int x = 0; x < stride; ++x) {
			vertices.set(z * stride + x, Vector3(x, height(x, z), z));
			normals.set(z * stride + x, Vector3(0, 1, 0));
		}
	}
	PackedInt32Array indices;
	for (int z = 0; z < QUADS; ++z) {
		for (int x = 0; x < QUADS; ++x) {
			const int a = z * stride + x;
			indices.push_back(a);
			indices.push_back(a + 1);
			indices.push_back(a + stride);
			indices.push_back(a + 1);
			indices.push_back(a + stride + 1);
			indices.push_back(a + stride);
		}
	}
	Array arrays;
	arrays.resize(ArrayMesh::ARRAY_MAX);
	arrays[ArrayMesh::ARRAY_VERTEX] = vertices;
	arrays[ArrayMesh::ARRAY_NORMAL] = normals;
	arrays[ArrayMesh::ARRAY_INDEX] = indices;
	return arrays;
}

Array make_flat_plane() {
	return make_surface([](int, int) { return PLANE_HEIGHT; });
}

// Height varying between about -2.5 and 7.3
Array make_wavy_surface() {
	return make_surface([](int x, int z) { return float(2.5f * Math::sin(0.5f * x) + 0.3f * z); });
}

Ref<FastNoiseLite> make_noise() {
	Ref<FastNoiseLite> noise;
	noise.instantiate();
	noise->set_seed(11);
	noise->set_frequency(0.15f);
	return noise;
}

Ref<VoxelInstanceGenerator> make_generator(const float min_height, const float falloff) {
	Ref<VoxelInstanceGenerator> generator;
	generator.instantiate();
	generator->set_emit_mode(VoxelInstanceGenerator::EMIT_FROM_FACES);
	generator->set_density(4.f);
	generator->set_noise_dimension(VoxelInstanceGenerator::DIMENSION_2D);
	generator->set_min_height(min_height);
	generator->set_min_height_falloff(falloff);
	return generator;
}

// A generator which leaves the height filter at its defaults
Ref<VoxelInstanceGenerator> make_unfiltered_generator() {
	Ref<VoxelInstanceGenerator> generator;
	generator.instantiate();
	generator->set_emit_mode(VoxelInstanceGenerator::EMIT_FROM_FACES);
	generator->set_density(4.f);
	generator->set_noise_dimension(VoxelInstanceGenerator::DIMENSION_2D);
	return generator;
}

// Properties are accessed by name so the tests also verify what scripts and resources see
void set_height_noise(VoxelInstanceGenerator &generator, Ref<FastNoiseLite> noise, const float distance) {
	generator.set(StringName("min_height_noise"), noise);
	generator.set(StringName("min_height_noise_distance"), distance);
}

StdVector<Transform3f> generate(
		VoxelInstanceGenerator &generator,
		const Array &arrays,
		const Vector3i grid_position,
		const int lod_index,
		const float block_size
) {
	StdVector<Transform3f> transforms;
	generator.generate_transforms(
			transforms,
			grid_position,
			lod_index,
			1,
			arrays,
			-1,
			-1,
			UP_MODE_POSITIVE_Y,
			0xff,
			block_size,
			Ref<VoxelGenerator>()
	);
	return transforms;
}

bool same_set(const StdVector<Transform3f> &a, const StdVector<Transform3f> &b) {
	if (a.size() != b.size()) {
		return false;
	}
	for (size_t i = 0; i < a.size(); ++i) {
		if (memcmp(&a[i], &b[i], sizeof(Transform3f)) != 0) {
			return false;
		}
	}
	return true;
}

bool contains_origin(const StdVector<Transform3f> &transforms, const Transform3f &t) {
	for (const Transform3f &other : transforms) {
		if (memcmp(&other.origin, &t.origin, sizeof(Vector3f)) == 0) {
			return true;
		}
	}
	return false;
}

float noise_at_world(
		const FastNoiseLite &noise,
		const Transform3f &t,
		const Vector3i grid_position,
		const float block_size
) {
	const Vector3 world = to_vec3(t.origin) + Vector3(grid_position) * block_size;
	return math::clamp(float(noise.get_noise_2d(world.x, world.z)), -1.f, 1.f);
}

// Checks, for one block of the plane, that the kept candidates are exactly those whose world-space noise value leaves
// the shifted minimum below the plane
void check_hard_limit_matches_world_noise(
		const Vector3i grid_position,
		const int lod_index,
		const float block_size,
		unsigned int &out_candidate_count,
		unsigned int &out_kept_count
) {
	const Array plane = make_flat_plane();
	Ref<FastNoiseLite> noise = make_noise();

	// Candidate positions do not depend on the height filter
	Ref<VoxelInstanceGenerator> all_generator = make_unfiltered_generator();
	const StdVector<Transform3f> candidates = generate(**all_generator, plane, grid_position, lod_index, block_size);

	Ref<VoxelInstanceGenerator> generator = make_generator(MIN_HEIGHT, 0.f);
	set_height_noise(**generator, noise, NOISE_DISTANCE);
	const StdVector<Transform3f> kept = generate(**generator, plane, grid_position, lod_index, block_size);

	unsigned int checked = 0;
	for (const Transform3f &t : candidates) {
		const float n = noise_at_world(**noise, t, grid_position, block_size);
		if (Math::abs(n - KEEP_NOISE_THRESHOLD) < 1e-3f) {
			continue;
		}
		++checked;
		ZN_TEST_ASSERT(contains_origin(kept, t) == (n < KEEP_NOISE_THRESHOLD));
	}
	ZN_TEST_ASSERT(checked > 200);
	for (const Transform3f &t : kept) {
		ZN_TEST_ASSERT(contains_origin(candidates, t));
	}
	out_candidate_count = candidates.size();
	out_kept_count = kept.size();
}

} // namespace min_height_noise
} // namespace

// Requirements: WRLD-12
void test_instance_generator_min_height_noise_default_is_inert() {
	using namespace min_height_noise;

	// The properties exist, and default to no noise
	{
		Ref<VoxelInstanceGenerator> generator = make_generator(1.f, 2.f);
		const Variant distance = generator->get(StringName("min_height_noise_distance"));
		ZN_TEST_ASSERT(distance.get_type() == Variant::FLOAT);
		ZN_TEST_ASSERT(float(distance) == 0.f);
		const Variant noise = generator->get(StringName("min_height_noise"));
		ZN_TEST_ASSERT(noise.get_type() == Variant::NIL || Ref<Resource>(noise).is_null());
	}

	const Array surface = make_wavy_surface();

	Ref<VoxelInstanceGenerator> untouched = make_generator(1.f, 2.f);
	const StdVector<Transform3f> reference = generate(**untouched, surface, Vector3i(1, 0, 2), 0, 16.f);
	ZN_TEST_ASSERT(reference.size() > 100);

	// Noise assigned but zero distance: identical, bit for bit
	{
		Ref<VoxelInstanceGenerator> generator = make_generator(1.f, 2.f);
		set_height_noise(**generator, make_noise(), 0.f);
		ZN_TEST_ASSERT(same_set(reference, generate(**generator, surface, Vector3i(1, 0, 2), 0, 16.f)));
	}
	// Distance without noise: identical, bit for bit
	{
		Ref<VoxelInstanceGenerator> generator = make_generator(1.f, 2.f);
		set_height_noise(**generator, Ref<FastNoiseLite>(), 3.f);
		ZN_TEST_ASSERT(same_set(reference, generate(**generator, surface, Vector3i(1, 0, 2), 0, 16.f)));
	}
	// Both set: the result differs, so the comparisons above are meaningful
	{
		Ref<VoxelInstanceGenerator> generator = make_generator(1.f, 2.f);
		set_height_noise(**generator, make_noise(), 3.f);
		ZN_TEST_ASSERT(!same_set(reference, generate(**generator, surface, Vector3i(1, 0, 2), 0, 16.f)));
	}
	// Without a minimum height there is no edge to move, even when a maximum height enables the height filter
	{
		Ref<VoxelInstanceGenerator> plain = make_unfiltered_generator();
		plain->set_max_height(3.f);
		Ref<VoxelInstanceGenerator> with_noise = make_unfiltered_generator();
		with_noise->set_max_height(3.f);
		set_height_noise(**with_noise, make_noise(), 3.f);
		ZN_TEST_ASSERT(same_set(
				generate(**plain, surface, Vector3i(1, 0, 2), 0, 16.f),
				generate(**with_noise, surface, Vector3i(1, 0, 2), 0, 16.f)
		));
	}
}

// Requirements: WRLD-12
void test_instance_generator_min_height_noise_moves_the_limit() {
	using namespace min_height_noise;

	unsigned int candidate_count = 0;
	unsigned int kept_count = 0;
	check_hard_limit_matches_world_noise(Vector3i(2, 0, 3), 0, 16.f, candidate_count, kept_count);
	// Neither everything nor nothing is kept: the limit really is patchy
	ZN_TEST_ASSERT(kept_count > candidate_count / 20);
	ZN_TEST_ASSERT(kept_count < candidate_count - candidate_count / 20);
}

// Requirements: WRLD-12
void test_instance_generator_min_height_noise_is_world_space_across_blocks_and_lod() {
	using namespace min_height_noise;

	// The same local mesh in two adjacent blocks: each follows the noise at its own world position
	unsigned int candidate_count = 0;
	unsigned int kept_count_a = 0;
	unsigned int kept_count_b = 0;
	check_hard_limit_matches_world_noise(Vector3i(0, 0, 0), 0, 16.f, candidate_count, kept_count_a);
	check_hard_limit_matches_world_noise(Vector3i(1, 0, 0), 0, 16.f, candidate_count, kept_count_b);

	{
		const Array plane = make_flat_plane();
		Ref<VoxelInstanceGenerator> generator = make_generator(MIN_HEIGHT, 0.f);
		set_height_noise(**generator, make_noise(), NOISE_DISTANCE);
		const StdVector<Transform3f> a = generate(**generator, plane, Vector3i(0, 0, 0), 0, 16.f);
		const StdVector<Transform3f> b = generate(**generator, plane, Vector3i(1, 0, 0), 0, 16.f);
		ZN_TEST_ASSERT(!same_set(a, b));
	}

	// A coarser LOD has a larger world-space block size, and the same rule applies
	check_hard_limit_matches_world_noise(Vector3i(1, 0, 2), 1, 32.f, candidate_count, kept_count_a);
}

// Requirements: WRLD-12
void test_instance_generator_min_height_noise_is_deterministic() {
	using namespace min_height_noise;

	const Array surface = make_wavy_surface();
	Ref<VoxelInstanceGenerator> generator = make_generator(1.f, 2.f);
	set_height_noise(**generator, make_noise(), 3.f);

	const StdVector<Transform3f> a = generate(**generator, surface, Vector3i(3, 0, -2), 0, 16.f);
	const StdVector<Transform3f> b = generate(**generator, surface, Vector3i(3, 0, -2), 0, 16.f);
	ZN_TEST_ASSERT(a.size() > 50);
	ZN_TEST_ASSERT(same_set(a, b));

	// A second generator with the same settings gives the same result
	Ref<VoxelInstanceGenerator> other = make_generator(1.f, 2.f);
	set_height_noise(**other, make_noise(), 3.f);
	ZN_TEST_ASSERT(same_set(a, generate(**other, surface, Vector3i(3, 0, -2), 0, 16.f)));
}

// Requirements: WRLD-12
void test_instance_generator_min_height_noise_with_falloff() {
	using namespace min_height_noise;

	const float falloff = 4.f;
	const Array plane = make_flat_plane();
	const Vector3i grid_position(0, 0, 1);
	Ref<FastNoiseLite> noise = make_noise();

	Ref<VoxelInstanceGenerator> all_generator = make_unfiltered_generator();
	const StdVector<Transform3f> candidates = generate(**all_generator, plane, grid_position, 0, 16.f);

	Ref<VoxelInstanceGenerator> generator = make_generator(MIN_HEIGHT, falloff);
	set_height_noise(**generator, noise, NOISE_DISTANCE);
	const StdVector<Transform3f> kept = generate(**generator, plane, grid_position, 0, 16.f);

	// The shifted minimum is `MIN_HEIGHT + NOISE_DISTANCE * n`, and density fades in over `falloff` above it
	const float always_keep_threshold = (PLANE_HEIGHT - falloff - MIN_HEIGHT) / NOISE_DISTANCE;
	unsigned int band_count = 0;
	unsigned int band_kept_count = 0;
	for (const Transform3f &t : candidates) {
		const float n = noise_at_world(**noise, t, grid_position, 16.f);
		if (Math::abs(n - KEEP_NOISE_THRESHOLD) < 1e-3f || Math::abs(n - always_keep_threshold) < 1e-3f) {
			continue;
		}
		const bool is_kept = contains_origin(kept, t);
		if (n > KEEP_NOISE_THRESHOLD) {
			ZN_TEST_ASSERT(!is_kept);
		} else if (n < always_keep_threshold) {
			ZN_TEST_ASSERT(is_kept);
		} else {
			++band_count;
			band_kept_count += is_kept ? 1 : 0;
		}
	}
	// Inside the falloff band density is partial: some candidates are kept and some are not
	ZN_TEST_ASSERT(band_count > 20);
	ZN_TEST_ASSERT(band_kept_count > 0);
	ZN_TEST_ASSERT(band_kept_count < band_count);
}

// Requirements: WRLD-12
void test_instance_generator_min_height_noise_properties_round_trip() {
	using namespace min_height_noise;

	Ref<VoxelInstanceGenerator> generator = make_generator(1.f, 2.f);
	Ref<FastNoiseLite> noise = make_noise();

	generator->set(StringName("min_height_noise_distance"), -5.f);
	ZN_TEST_ASSERT(float(generator->get(StringName("min_height_noise_distance"))) == 0.f);
	generator->set(StringName("min_height_noise_distance"), 400.f);
	ZN_TEST_ASSERT(float(generator->get(StringName("min_height_noise_distance"))) == 400.f);

	set_height_noise(**generator, noise, 2.5f);
	ZN_TEST_ASSERT(generator->get(StringName("min_height_noise")).get_type() == Variant::OBJECT);

	// Resources are copied through their stored properties
	Ref<VoxelInstanceGenerator> copy = generator->duplicate();
	ZN_TEST_ASSERT(copy.is_valid());
	ZN_TEST_ASSERT(float(copy->get(StringName("min_height_noise_distance"))) == 2.5f);
	ZN_TEST_ASSERT(Ref<FastNoiseLite>(copy->get(StringName("min_height_noise"))).is_valid());

	// Both properties are stored with the resource
	List<PropertyInfo> properties;
	generator->get_property_list(&properties);
	bool found_noise = false;
	bool found_distance = false;
	for (const PropertyInfo &p : properties) {
		if (p.name == "min_height_noise") {
			found_noise = (p.usage & PROPERTY_USAGE_STORAGE) != 0;
		} else if (p.name == "min_height_noise_distance") {
			found_distance = (p.usage & PROPERTY_USAGE_STORAGE) != 0;
		}
	}
	ZN_TEST_ASSERT(found_noise);
	ZN_TEST_ASSERT(found_distance);

#ifdef TOOLS_ENABLED
	// The distance is hidden in the inspector while there is no noise to apply it to
	{
		Ref<VoxelInstanceGenerator> without_noise = make_generator(1.f, 2.f);
		List<PropertyInfo> properties_without_noise;
		without_noise->get_property_list(&properties_without_noise);
		bool found = false;
		for (const PropertyInfo &p : properties_without_noise) {
			if (p.name == "min_height_noise_distance") {
				found = true;
				ZN_TEST_ASSERT((p.usage & PROPERTY_USAGE_EDITOR) == 0);
			}
		}
		ZN_TEST_ASSERT(found);
		for (const PropertyInfo &p : properties) {
			if (p.name == "min_height_noise_distance") {
				ZN_TEST_ASSERT((p.usage & PROPERTY_USAGE_EDITOR) != 0);
			}
		}
	}
#endif
}

} // namespace zylann::voxel::tests
