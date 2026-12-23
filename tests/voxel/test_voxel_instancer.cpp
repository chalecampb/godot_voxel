#include "test_voxel_instancer.h"
#include "../../generators/voxel_generator.h"
#include "../../streams/instance_data.h"
#include "../../terrain/instancing/voxel_instance_generator.h"
#include "../../util/godot/classes/array_mesh.h"
#include "../../util/godot/classes/noise.h"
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

// Ground described by a signed distance which only depends on height. Negative is solid.
class HeightSdfGenerator : public VoxelGenerator {
public:
	float (*sd_at_height)(float) = nullptr;

	bool supports_series_generation() const override {
		return true;
	}

	void generate_series(
			Span<const float> positions_x,
			Span<const float> positions_y,
			Span<const float> positions_z,
			unsigned int channel,
			Span<float> out_values,
			Vector3f min_pos,
			Vector3f max_pos
	) override {
		for (unsigned int i = 0; i < positions_y.size(); ++i) {
			out_values[i] = sd_at_height(positions_y[i]);
		}
	}
};

// Noise chosen per point: 1 for points with x below 4, almost 0 for the others.
class StepNoise : public Noise {
public:
	static constexpr float SMALL_VALUE = 0.000001f;

	real_t get_value(real_t x) const {
		return x < 4 ? 1 : SMALL_VALUE;
	}

	real_t get_noise_1d(real_t p_x) const override {
		return get_value(p_x);
	}
	real_t get_noise_2dv(Vector2 p_v) const override {
		return get_value(p_v.x);
	}
	real_t get_noise_2d(real_t p_x, real_t p_y) const override {
		return get_value(p_x);
	}
	real_t get_noise_3dv(Vector3 p_v) const override {
		return get_value(p_v.x);
	}
	real_t get_noise_3d(real_t p_x, real_t p_y, real_t p_z) const override {
		return get_value(p_x);
	}
};

// Emits one instance per vertex, snapped against `sd_at_height`, standing along the vertex normal.
StdVector<Transform3f> generate_snapped(
		const PackedVector3Array &vertices,
		const PackedVector3Array &normals,
		float (*sd_at_height)(float),
		const float search_distance,
		const int sample_count,
		const bool discard_misses,
		// If valid, instance scales range from 1 to 101, multiplied by this noise
		const Ref<Noise> scale_noise = Ref<Noise>()
) {
	PackedInt32Array indices;
	indices.push_back(0);
	indices.push_back(1);
	indices.push_back(2);

	Array mesh_arrays;
	mesh_arrays.resize(ArrayMesh::ARRAY_MAX);
	mesh_arrays[ArrayMesh::ARRAY_VERTEX] = vertices;
	mesh_arrays[ArrayMesh::ARRAY_NORMAL] = normals;
	mesh_arrays[ArrayMesh::ARRAY_INDEX] = indices;

	Ref<HeightSdfGenerator> voxel_generator;
	voxel_generator.instantiate();
	voxel_generator->sd_at_height = sd_at_height;

	Ref<VoxelInstanceGenerator> generator;
	generator.instantiate();
	generator->set_emit_mode(VoxelInstanceGenerator::EMIT_FROM_VERTICES);
	generator->set_density(1.f);
	generator->set_vertical_alignment(0.f);
	generator->set_snap_to_generator_sdf_enabled(true);
	generator->set_snap_to_generator_sdf_search_distance(search_distance);
	generator->set_snap_to_generator_sdf_sample_count(sample_count);
	generator->set_snap_to_generator_sdf_discard_misses(discard_misses);
	if (scale_noise.is_valid()) {
		generator->set_noise(scale_noise);
		generator->set_noise_on_scale(1.f);
		generator->set_min_scale(1.f);
		generator->set_max_scale(101.f);
		generator->set_random_rotation(false);
	}

	StdVector<Transform3f> transforms;
	generator->generate_transforms(
			transforms, Vector3i(0, 0, 0), 0, 0, mesh_arrays, -1, -1, UP_MODE_POSITIVE_Y, 0xff, 16.f, voxel_generator
	);
	return transforms;
}

bool is_near(const float a, const float b) {
	return Math::abs(a - b) < 0.001f;
}

} // namespace

void test_instance_generator_sdf_snap_discard_misses() {
	const Vector3 up(0, 1, 0);
	const Vector3 tilted = Vector3(0, 1, 0.2).normalized();

	// Buried, floating, then good. The good one has its own normal to check normals stay with their positions.
	PackedVector3Array vertices;
	vertices.push_back(Vector3(1, -3, 1));
	vertices.push_back(Vector3(5, 3, 5));
	vertices.push_back(Vector3(9, 0.3, 9));

	PackedVector3Array normals;
	normals.push_back(up);
	normals.push_back(up);
	normals.push_back(tilted);

	float (*const ground)(float) = [](const float y) { return y; };

	const StdVector<Transform3f> kept = generate_snapped(vertices, normals, ground, 0.65f, 2, false);
	ZN_TEST_ASSERT(kept.size() == 3);

	const StdVector<Transform3f> filtered = generate_snapped(vertices, normals, ground, 0.65f, 2, true);
	ZN_TEST_ASSERT(filtered.size() == 1);
	ZN_TEST_ASSERT(is_near(filtered[0].origin.x, 9.f));
	ZN_TEST_ASSERT(is_near(filtered[0].origin.y, 0.f));
	ZN_TEST_ASSERT(to_basis3(filtered[0].basis).get_column(1).distance_to(tilted) < 0.001);

	// Noise values stay with their points. The buried and floating points come first; the buried one has a large noise
	// value and the good one almost none. Scales are drawn in output order, so discarding changes which random number
	// the good point gets: its noise value is small enough to keep it at the minimum scale whatever the number is.
	// Had it taken the noise of a discarded point, its scale would be random between 1 and 101.
	Ref<StepNoise> noise;
	noise.instantiate();
	const StdVector<Transform3f> noisy_kept = generate_snapped(vertices, normals, ground, 0.65f, 2, false, noise);
	const StdVector<Transform3f> noisy_filtered = generate_snapped(vertices, normals, ground, 0.65f, 2, true, noise);
	ZN_TEST_ASSERT(noisy_kept.size() == 3);
	ZN_TEST_ASSERT(noisy_filtered.size() == 1);
	const float kept_scale = to_basis3(noisy_kept[2].basis).get_column(1).length();
	const float filtered_scale = to_basis3(noisy_filtered[0].basis).get_column(1).length();
	ZN_TEST_ASSERT(is_near(kept_scale, 1.f));
	ZN_TEST_ASSERT(is_near(filtered_scale, kept_scale));

	// Air, then a solid layer, then air: the surface above the layer is found even though the lowest sample is in
	// air.
	PackedVector3Array layered_vertices;
	layered_vertices.push_back(Vector3(1, 0.25, 1));
	layered_vertices.push_back(Vector3(5, 0.25, 5));
	layered_vertices.push_back(Vector3(9, 0.25, 9));
	PackedVector3Array layered_normals;
	layered_normals.push_back(up);
	layered_normals.push_back(up);
	layered_normals.push_back(up);

	float (*const layer)(float) = [](const float y) { return math::max(y, -1.f - y); };

	const StdVector<Transform3f> on_layer = generate_snapped(layered_vertices, layered_normals, layer, 1.5f, 4, true);
	ZN_TEST_ASSERT(on_layer.size() == 3);
	ZN_TEST_ASSERT(is_near(on_layer[0].origin.y, 0.f));
}

void test_instance_generator_sdf_snap_fallback_picks_nearest_sample() {
	// Buried, floating and good, with no discarding: a miss goes to the sample closest to the surface.
	PackedVector3Array vertices;
	vertices.push_back(Vector3(1, -3, 1));
	vertices.push_back(Vector3(5, 3, 5));
	vertices.push_back(Vector3(9, 0.3, 9));

	PackedVector3Array normals;
	normals.push_back(Vector3(0, 1, 0));
	normals.push_back(Vector3(0, 1, 0));
	normals.push_back(Vector3(0, 1, 0));

	float (*const ground)(float) = [](const float y) { return y; };

	const StdVector<Transform3f> transforms = generate_snapped(vertices, normals, ground, 0.65f, 2, false);
	ZN_TEST_ASSERT(transforms.size() == 3);
	// The first sample is buried too, the upper one is nearer
	ZN_TEST_ASSERT(is_near(transforms[0].origin.y, -2.35f));
	ZN_TEST_ASSERT(is_near(transforms[1].origin.y, 2.35f));
	ZN_TEST_ASSERT(is_near(transforms[2].origin.y, 0.f));
}

} // namespace zylann::voxel::tests
