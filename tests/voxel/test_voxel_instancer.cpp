#include "test_voxel_instancer.h"
#include "../../generators/voxel_generator.h"
#ifdef VOXEL_ENABLE_SMOOTH_MESHING
#include "../../meshers/transvoxel/voxel_mesher_transvoxel.h"
#endif
#include "../../storage/voxel_buffer.h"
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
namespace geometry_seeding {

// A grid mesh of 1x1 quads, two triangles per quad, with a deterministic height field. The "edited" variant displaces
// a disc, adds extra triangles at the start of the index buffer and rotates the vertex order of every other triangle.
// That is everything a mesh can do between two generations of the same block, except for changing unrelated geometry.

enum MeshVariant { VARIANT_ORIGINAL, VARIANT_EDITED, VARIANT_FLAT };

constexpr int QUADS = 16;
constexpr float DISC_RADIUS = 3.f;
constexpr float DISC_CENTER_X = 8.f;
constexpr float DISC_CENTER_Z = 8.f;
constexpr unsigned int EXTRA_TRIANGLE_COUNT = 20;

float height_original(const float x, const float z) {
	return 0.4f * Math::sin(0.7f * x) + 0.3f * Math::cos(0.5f * z) + 0.05f * x;
}

float height_edited(const float x, const float z) {
	float h = height_original(x, z);
	const float dx = x - DISC_CENTER_X;
	const float dz = z - DISC_CENTER_Z;
	if (dx * dx + dz * dz < DISC_RADIUS * DISC_RADIUS) {
		h += 0.5f;
	}
	return h;
}

float height_of(const MeshVariant variant, const float x, const float z) {
	switch (variant) {
		case VARIANT_ORIGINAL:
			return height_original(x, z);
		case VARIANT_EDITED:
			return height_edited(x, z);
		default:
			return 0.f;
	}
}

struct GridMesh {
	Array arrays;
	PackedVector3Array vertices;
	PackedVector3Array normals;
};

GridMesh make_grid_mesh(const MeshVariant variant, const int quads) {
	GridMesh mesh;
	const int stride = quads + 1;

	mesh.vertices.resize(stride * stride);
	mesh.normals.resize(stride * stride);
	for (int z = 0; z < stride; ++z) {
		for (int x = 0; x < stride; ++x) {
			const float fx = x;
			const float fz = z;
			const float eps = 0.01f;
			const float dhdx = (height_of(variant, fx + eps, fz) - height_of(variant, fx - eps, fz)) / (2.f * eps);
			const float dhdz = (height_of(variant, fx, fz + eps) - height_of(variant, fx, fz - eps)) / (2.f * eps);
			mesh.vertices.set(z * stride + x, Vector3(fx, height_of(variant, fx, fz), fz));
			mesh.normals.set(z * stride + x, Vector3(-dhdx, 1.f, -dhdz).normalized());
		}
	}

	PackedInt32Array indices;
	if (variant == VARIANT_EDITED) {
		// Extra triangles (duplicates of a triangle inside the disc) at the start of the index buffer
		for (unsigned int i = 0; i < EXTRA_TRIANGLE_COUNT; ++i) {
			indices.push_back(7 * stride + 7);
			indices.push_back(7 * stride + 8);
			indices.push_back(8 * stride + 7);
		}
	}
	for (int qz = 0; qz < quads; ++qz) {
		for (int qx = 0; qx < quads; ++qx) {
			const int a = qz * stride + qx;
			const int b = a + 1;
			const int c = a + stride;
			const int d = c + 1;
			if (variant == VARIANT_EDITED && ((qx + qz) & 1) == 1) {
				// Same triangles, rotated vertex order
				indices.push_back(b);
				indices.push_back(c);
				indices.push_back(a);
				indices.push_back(d);
				indices.push_back(c);
				indices.push_back(b);
			} else {
				indices.push_back(a);
				indices.push_back(b);
				indices.push_back(c);
				indices.push_back(b);
				indices.push_back(d);
				indices.push_back(c);
			}
		}
	}

	mesh.arrays.resize(ArrayMesh::ARRAY_MAX);
	mesh.arrays[ArrayMesh::ARRAY_VERTEX] = mesh.vertices;
	mesh.arrays[ArrayMesh::ARRAY_NORMAL] = mesh.normals;
	mesh.arrays[ArrayMesh::ARRAY_INDEX] = indices;
	return mesh;
}

// Vertices whose position or normal differ between the two meshes
StdVector<bool> find_changed_vertices(const GridMesh &a, const GridMesh &b) {
	StdVector<bool> changed;
	ZN_TEST_ASSERT(a.vertices.size() == b.vertices.size());
	for (int i = 0; i < a.vertices.size(); ++i) {
		changed.push_back(a.vertices[i] != b.vertices[i] || a.normals[i] != b.normals[i]);
	}
	return changed;
}

bool is_vertex_changed(const StdVector<bool> &changed, const int x, const int z) {
	return changed[z * (QUADS + 1) + x];
}

bool is_origin_in_changed_quad(const StdVector<bool> &changed, const Transform3f &t) {
	const int qx = math::clamp(int(Math::floor(t.origin.x)), 0, QUADS - 1);
	const int qz = math::clamp(int(Math::floor(t.origin.z)), 0, QUADS - 1);
	return is_vertex_changed(changed, qx, qz) || is_vertex_changed(changed, qx + 1, qz) ||
			is_vertex_changed(changed, qx, qz + 1) || is_vertex_changed(changed, qx + 1, qz + 1);
}

bool is_origin_on_changed_vertex(const StdVector<bool> &changed, const Transform3f &t) {
	const int x = math::clamp(int(Math::round(t.origin.x)), 0, QUADS);
	const int z = math::clamp(int(Math::round(t.origin.z)), 0, QUADS);
	return is_vertex_changed(changed, x, z);
}

bool same_bits(const Transform3f &a, const Transform3f &b) {
	return memcmp(&a, &b, sizeof(Transform3f)) == 0;
}

bool contains_bits(const StdVector<Transform3f> &transforms, const Transform3f &t) {
	for (const Transform3f &other : transforms) {
		if (same_bits(other, t)) {
			return true;
		}
	}
	return false;
}

bool same_origin_bits(const Transform3f &a, const Transform3f &b) {
	return memcmp(&a.origin, &b.origin, sizeof(Vector3f)) == 0;
}

// Generator with every per-candidate random draw enabled
Ref<VoxelInstanceGenerator> make_generator(const VoxelInstanceGenerator::EmitMode emit_mode, const float density) {
	Ref<VoxelInstanceGenerator> generator;
	generator.instantiate();
	generator->set_emit_mode(emit_mode);
	generator->set_density(density);
	generator->set_random_rotation(true);
	generator->set_min_scale(0.7f);
	generator->set_max_scale(1.3f);
	generator->set_geometry_seeding_enabled(true);
	return generator;
}

void enable_noise_and_slope_falloff(VoxelInstanceGenerator &generator) {
	Ref<FastNoiseLite> noise;
	noise.instantiate();
	noise->set_seed(7);
	noise->set_frequency(0.2f);
	generator.set_noise(noise);
	generator.set_noise_dimension(VoxelInstanceGenerator::DIMENSION_2D);
	generator.set_noise_falloff(0.5f);
	generator.set_min_slope_degrees(0.f);
	generator.set_max_slope_degrees(20.f);
	generator.set_max_slope_falloff_degrees(8.f);
}

StdVector<Transform3f> generate(
		VoxelInstanceGenerator &generator,
		const Array &arrays,
		const int layer_id,
		const float block_size
) {
	StdVector<Transform3f> transforms;
	generator.generate_transforms(
			transforms,
			Vector3i(0, 0, 0),
			0,
			layer_id,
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

// Asserts that every transform of `a` and `b` which does not come from changed geometry exists bit-identically in the
// other set. Returns the number of unchanged transforms found in `a`.
template <typename TIsChanged>
unsigned int assert_unchanged_transforms_match(
		const StdVector<Transform3f> &a,
		const StdVector<Transform3f> &b,
		TIsChanged is_changed
) {
	unsigned int unchanged_count = 0;
	for (const Transform3f &t : a) {
		if (!is_changed(t)) {
			++unchanged_count;
			ZN_TEST_ASSERT(contains_bits(b, t));
		}
	}
	for (const Transform3f &t : b) {
		if (!is_changed(t)) {
			ZN_TEST_ASSERT(contains_bits(a, t));
		}
	}
	return unchanged_count;
}

} // namespace geometry_seeding
} // namespace

// Generating a block again after its mesh changed elsewhere must reproduce every instance on unchanged triangles.
void test_instance_generator_geometry_seeding_reproduces_unchanged_triangles() {
	using namespace geometry_seeding;

	const GridMesh mesh_a = make_grid_mesh(VARIANT_ORIGINAL, QUADS);
	const GridMesh mesh_b = make_grid_mesh(VARIANT_EDITED, QUADS);
	const StdVector<bool> changed = find_changed_vertices(mesh_a, mesh_b);

	Ref<VoxelInstanceGenerator> generator = make_generator(VoxelInstanceGenerator::EMIT_FROM_FACES, 8.f);
	enable_noise_and_slope_falloff(**generator);

	const StdVector<Transform3f> a = generate(**generator, mesh_a.arrays, 1, 16.f);
	const StdVector<Transform3f> b = generate(**generator, mesh_b.arrays, 1, 16.f);
	ZN_TEST_ASSERT(a.size() > 50);

	const unsigned int unchanged_count = assert_unchanged_transforms_match(a, b, [&changed](const Transform3f &t) {
		return is_origin_in_changed_quad(changed, t);
	});
	// Make sure the check had something to compare, and that the edit really changed something
	ZN_TEST_ASSERT(unchanged_count > 50);
	ZN_TEST_ASSERT(unchanged_count < a.size());
}

#ifdef VOXEL_ENABLE_SMOOTH_MESHING

// Same guarantee with a real mesher: an SDF edit only changes instances near the edit.
void test_instance_generator_geometry_seeding_survives_sdf_edit() {
	struct L {
		static Array build_surface_arrays(const bool carve, const Vector3 sphere_center, const float sphere_radius) {
			VoxelBuffer voxels(VoxelBuffer::ALLOCATOR_DEFAULT);
			voxels.create(Vector3iUtil::create(34));
			Vector3i pos;
			for (pos.z = 0; pos.z < voxels.get_size().z; ++pos.z) {
				for (pos.x = 0; pos.x < voxels.get_size().x; ++pos.x) {
					for (pos.y = 0; pos.y < voxels.get_size().y; ++pos.y) {
						// Gently sloped plane
						float sd = (float(pos.y) - (17.3f + 0.12f * float(pos.x))) * 0.99f;
						if (carve) {
							const float d = (Vector3(pos) - sphere_center).length();
							sd = math::max(sd, sphere_radius - d);
						}
						voxels.set_voxel_f(sd, pos, VoxelBuffer::CHANNEL_SDF);
					}
				}
			}
			Ref<VoxelMesherTransvoxel> mesher;
			mesher.instantiate();
			VoxelMesher::Output output;
			mesher->build(output, VoxelMesher::Input{ voxels, nullptr, Vector3i(), 0, false, false, false });
			ZN_TEST_ASSERT(!VoxelMesher::is_mesh_empty(output.surfaces));
			return output.surfaces[0].arrays;
		}
	};

	using namespace geometry_seeding;

	const float radius = 3.f;
	const Vector3 center_in_voxels(17.f, 19.f, 17.f);
	// Mesh coordinates are relative to the block origin, which is offset by the mesher's minimum padding
	const Vector3 center = center_in_voxels - Vector3(1, 1, 1);

	const Array arrays_a = L::build_surface_arrays(false, center_in_voxels, radius);
	const Array arrays_b = L::build_surface_arrays(true, center_in_voxels, radius);

	Ref<VoxelInstanceGenerator> generator = make_generator(VoxelInstanceGenerator::EMIT_FROM_FACES, 6.f);
	enable_noise_and_slope_falloff(**generator);

	const StdVector<Transform3f> a = generate(**generator, arrays_a, 1, 32.f);
	const StdVector<Transform3f> b = generate(**generator, arrays_b, 1, 32.f);
	ZN_TEST_ASSERT(a.size() > 100);

	const float safe_distance = radius + 3.f;
	const unsigned int unchanged_count =
			assert_unchanged_transforms_match(a, b, [center, safe_distance](const Transform3f &t) {
				// "Changed" is everything that is not provably far from the edit
				return (to_vec3(t.origin) - center).length() <= safe_distance;
			});
	ZN_TEST_ASSERT(unchanged_count > 100);
	ZN_TEST_ASSERT(unchanged_count < a.size());
}

#endif // VOXEL_ENABLE_SMOOTH_MESHING

// The seed must include the layer, so layers sharing a mesh do not place instances at the same spots.
void test_instance_generator_geometry_seeding_layer_decorrelation() {
	using namespace geometry_seeding;

	const GridMesh mesh = make_grid_mesh(VARIANT_ORIGINAL, QUADS);
	Ref<VoxelInstanceGenerator> generator = make_generator(VoxelInstanceGenerator::EMIT_FROM_FACES, 2.f);

	const StdVector<Transform3f> layer1 = generate(**generator, mesh.arrays, 1, 16.f);
	const StdVector<Transform3f> layer2 = generate(**generator, mesh.arrays, 2, 16.f);
	ZN_TEST_ASSERT(layer1.size() > 100);
	ZN_TEST_ASSERT(layer2.size() > 100);

	unsigned int shared_count = 0;
	for (const Transform3f &t1 : layer1) {
		for (const Transform3f &t2 : layer2) {
			if (same_origin_bits(t1, t2)) {
				++shared_count;
				break;
			}
		}
	}
	ZN_TEST_ASSERT(shared_count * 20 < layer1.size());
}

// On average, the instance count follows the density.
void test_instance_generator_geometry_seeding_density() {
	using namespace geometry_seeding;

	const int quads = 64;
	const GridMesh mesh = make_grid_mesh(VARIANT_FLAT, quads);
	const float density = 0.5f;
	Ref<VoxelInstanceGenerator> generator = make_generator(VoxelInstanceGenerator::EMIT_FROM_FACES, density);

	const StdVector<Transform3f> transforms = generate(**generator, mesh.arrays, 1, float(quads));
	const float expected = float(quads * quads) * density;
	ZN_TEST_ASSERT(Math::abs(float(transforms.size()) - expected) <= 0.03f * expected);
}

// The other emit modes: unchanged elements are reproduced, and the fast mode falls back to the per-triangle path.
void test_instance_generator_geometry_seeding_modes() {
	using namespace geometry_seeding;

	const GridMesh mesh_a = make_grid_mesh(VARIANT_ORIGINAL, QUADS);
	const GridMesh mesh_b = make_grid_mesh(VARIANT_EDITED, QUADS);
	const StdVector<bool> changed = find_changed_vertices(mesh_a, mesh_b);

	{
		Ref<VoxelInstanceGenerator> generator = make_generator(VoxelInstanceGenerator::EMIT_FROM_VERTICES, 0.5f);
		const StdVector<Transform3f> a = generate(**generator, mesh_a.arrays, 1, 16.f);
		const StdVector<Transform3f> b = generate(**generator, mesh_b.arrays, 1, 16.f);
		ZN_TEST_ASSERT(a.size() > 20);
		const unsigned int unchanged_count = assert_unchanged_transforms_match(a, b, [&changed](const Transform3f &t) {
			return is_origin_on_changed_vertex(changed, t);
		});
		ZN_TEST_ASSERT(unchanged_count > 20);
	}
	{
		Ref<VoxelInstanceGenerator> generator = make_generator(VoxelInstanceGenerator::EMIT_ONE_PER_TRIANGLE, 1.f);
		const StdVector<Transform3f> a = generate(**generator, mesh_a.arrays, 1, 16.f);
		const StdVector<Transform3f> b = generate(**generator, mesh_b.arrays, 1, 16.f);
		ZN_TEST_ASSERT(a.size() > 100);
		const unsigned int unchanged_count = assert_unchanged_transforms_match(a, b, [&changed](const Transform3f &t) {
			return is_origin_in_changed_quad(changed, t);
		});
		ZN_TEST_ASSERT(unchanged_count > 100);
	}
	{
		Ref<VoxelInstanceGenerator> fast = make_generator(VoxelInstanceGenerator::EMIT_FROM_FACES_FAST, 2.f);
		Ref<VoxelInstanceGenerator> faces = make_generator(VoxelInstanceGenerator::EMIT_FROM_FACES, 2.f);
		const StdVector<Transform3f> from_fast = generate(**fast, mesh_a.arrays, 1, 16.f);
		const StdVector<Transform3f> from_faces = generate(**faces, mesh_a.arrays, 1, 16.f);
		ZN_TEST_ASSERT(from_faces.size() > 50);
		ZN_TEST_ASSERT(from_fast.size() == from_faces.size());
		for (unsigned int i = 0; i < from_fast.size(); ++i) {
			ZN_TEST_ASSERT(same_bits(from_fast[i], from_faces[i]));
		}
	}
}

} // namespace zylann::voxel::tests
