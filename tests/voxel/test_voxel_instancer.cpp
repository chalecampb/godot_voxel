#include "test_voxel_instancer.h"
#include "../../generators/graph/voxel_generator_graph.h"
#include "../../generators/voxel_generator.h"
#ifdef VOXEL_ENABLE_SMOOTH_MESHING
#include "../../meshers/transvoxel/voxel_mesher_transvoxel.h"
#endif
#include "../../storage/voxel_buffer.h"
#include "../../storage/voxel_format.h"
#include "../../streams/instance_data.h"
#include "../../terrain/instancing/voxel_instance_generator.h"
#include "../../terrain/instancing/voxel_instance_library_multimesh_item.h"
#include "../../terrain/instancing/voxel_instancer.h"
#include "../../util/godot/classes/array_mesh.h"
#include "../../util/godot/classes/fast_noise_lite.h"
#include "../../util/godot/classes/noise.h"
#include "../../util/godot/core/packed_arrays.h"
#include "../../util/math/conv.h"
#include "../../util/testing/test_macros.h"
#include "../../util/thread/thread.h"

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

// Requirements: WRLD-12
void test_instancer_near_mesh_neighborhood_selection() {
	Ref<VoxelInstanceLibraryMultiMeshItem> item;
	item.instantiate();
	ZN_TEST_ASSERT(!item->get_use_near_mesh_neighborhood());
	item->set_use_near_mesh_neighborhood(true);
	ZN_TEST_ASSERT(item->get_use_near_mesh_neighborhood());
	item->set_use_near_mesh_neighborhood(false);
	ZN_TEST_ASSERT(!item->get_use_near_mesh_neighborhood());

	const Vector3 camera_center(16.f, 800.f, 16.f);
	for (int z = -1; z <= 1; ++z) {
		for (int x = -1; x <= 1; ++x) {
			ZN_TEST_ASSERT(
					detail::select_near_mesh_lod_index(camera_center, 32, Vector3i(x, 0, z)) == 0
			);
		}
	}
	ZN_TEST_ASSERT(detail::select_near_mesh_lod_index(camera_center, 32, Vector3i(2, 0, 0)) == 1);
	ZN_TEST_ASSERT(detail::select_near_mesh_lod_index(camera_center, 32, Vector3i(2, 9, 2)) == 1);

	// Crossing in either direction moves the protected square immediately, including diagonals.
	ZN_TEST_ASSERT(detail::select_near_mesh_lod_index(Vector3(31.99f, 0, 31.99f), 32, Vector3i(1, 0, 1)) == 0);
	ZN_TEST_ASSERT(detail::select_near_mesh_lod_index(Vector3(32.01f, 0, 32.01f), 32, Vector3i(1, 0, 1)) == 0);
	ZN_TEST_ASSERT(detail::select_near_mesh_lod_index(Vector3(32.01f, 0, 32.01f), 32, Vector3i(-1, 0, -1)) == 1);
	ZN_TEST_ASSERT(detail::select_near_mesh_lod_index(Vector3(31.99f, 0, 31.99f), 32, Vector3i(-1, 0, -1)) == 0);

	// Floor, rather than truncation, keeps negative coordinates in the correct signed column.
	const Vector3 negative_camera(-0.01f, -300.f, -32.01f);
	ZN_TEST_ASSERT(detail::select_near_mesh_lod_index(negative_camera, 32, Vector3i(-2, 0, -3)) == 0);
	ZN_TEST_ASSERT(detail::select_near_mesh_lod_index(negative_camera, 32, Vector3i(0, 7, -1)) == 0);
	ZN_TEST_ASSERT(detail::select_near_mesh_lod_index(negative_camera, 32, Vector3i(1, 0, -1)) == 1);

	// Selection uses each terrain LOD's actual block size, not a fixed 32 m footprint.
	ZN_TEST_ASSERT(detail::select_near_mesh_lod_index(Vector3(15.99f, 0, 0), 8, Vector3i(2, 0, 0)) == 0);
	ZN_TEST_ASSERT(detail::select_near_mesh_lod_index(Vector3(16.01f, 0, 0), 8, Vector3i(3, 0, 0)) == 0);
	ZN_TEST_ASSERT(detail::select_near_mesh_lod_index(Vector3(16.01f, 0, 0), 8, Vector3i(0, 0, 0)) == 1);

	// The far mesh remains visible until the existing hysteresis hides it, and a hidden block
	// re-enters only below the final hide distance. The 0/1 neighborhood choice is independent.
	ZN_TEST_ASSERT(
			detail::select_near_mesh_lod_index_with_hide(camera_center, 32, Vector3i(0, 0, 0), 1, 104.f * 104.f, 100.f, true) == 0
	);
	ZN_TEST_ASSERT(
			detail::select_near_mesh_lod_index_with_hide(camera_center, 32, Vector3i(0, 0, 0), 1, 106.f * 106.f, 100.f, true) == 2
	);
	ZN_TEST_ASSERT(
			detail::select_near_mesh_lod_index_with_hide(camera_center, 32, Vector3i(0, 0, 0), 2, 99.f * 99.f, 100.f, true) == 0
	);
	ZN_TEST_ASSERT(
			detail::select_near_mesh_lod_index_with_hide(camera_center, 32, Vector3i(0, 0, 0), 2, 100.f * 100.f, 100.f, true) == 2
	);
	ZN_TEST_ASSERT(
			detail::select_near_mesh_lod_index_with_hide(camera_center, 32, Vector3i(2, 0, 0), 2, 1000.f * 1000.f, 100.f, false) == 1
	);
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

// Geometry seeding draws every candidate's rotation and scale from a seed stored next to its position, so removing
// misses must remove their seeds too
void test_instance_generator_sdf_snap_discard_misses_keeps_seeded_instances() {
	struct L {
		static float sd_at_height(const float y) {
			return y - 0.4f;
		}

		static StdVector<Transform3f> generate(const Array &arrays, const bool snap, const bool discard_misses) {
			Ref<HeightSdfGenerator> voxel_generator;
			voxel_generator.instantiate();
			voxel_generator->sd_at_height = sd_at_height;

			Ref<VoxelInstanceGenerator> generator =
					geometry_seeding::make_generator(VoxelInstanceGenerator::EMIT_FROM_FACES, 0.5f);
			generator->set_snap_to_generator_sdf_enabled(snap);
			generator->set_snap_to_generator_sdf_search_distance(0.3f);
			generator->set_snap_to_generator_sdf_sample_count(2);
			generator->set_snap_to_generator_sdf_discard_misses(discard_misses);

			StdVector<Transform3f> transforms;
			generator->generate_transforms(
					transforms, Vector3i(0, 0, 0), 0, 0, arrays, -1, -1, UP_MODE_POSITIVE_Y, 0xff, 16.f, voxel_generator
			);
			return transforms;
		}
	};

	// Heights vary by more than the search distance, so hits and misses are mixed. Normals point up, so that the two
	// samples of a candidate are 0.3 below and above it
	geometry_seeding::GridMesh mesh = geometry_seeding::make_grid_mesh(geometry_seeding::VARIANT_ORIGINAL, 16);
	mesh.normals.fill(Vector3(0, 1, 0));
	mesh.arrays[ArrayMesh::ARRAY_NORMAL] = mesh.normals;

	// Without discarding, nothing is removed, so the lists with and without snapping are in the same order
	const StdVector<Transform3f> unsnapped = L::generate(mesh.arrays, false, false);
	const StdVector<Transform3f> all = L::generate(mesh.arrays, true, false);
	const StdVector<Transform3f> kept = L::generate(mesh.arrays, true, true);
	ZN_TEST_ASSERT(all.size() == unsnapped.size());

	unsigned int hit_count = 0;
	bool miss_seen = false;
	bool hit_after_miss = false;
	for (unsigned int i = 0; i < unsnapped.size(); ++i) {
		const float y = unsnapped[i].origin.y;
		if (L::sd_at_height(y - 0.3f) < 0.f && L::sd_at_height(y + 0.3f) > 0.f) {
			++hit_count;
			hit_after_miss = hit_after_miss || miss_seen;
			// Same position, rotation and scale
			ZN_TEST_ASSERT(geometry_seeding::contains_bits(kept, all[i]));
		} else {
			miss_seen = true;
		}
	}
	ZN_TEST_ASSERT(hit_count > 10);
	ZN_TEST_ASSERT(hit_after_miss);
	ZN_TEST_ASSERT(kept.size() == hit_count);
}

void test_instance_generator_block_transforms_match_separate_steps() {
#ifdef VOXEL_ENABLE_SMOOTH_MESHING
	// Ground at y = 10
	Ref<VoxelGeneratorGraph> generator;
	generator.instantiate();
	{
		pg::VoxelGraphFunction &g = **generator->get_main_function();
		const uint32_t n_in_y = g.create_node(pg::VoxelGraphFunction::NODE_INPUT_Y, Vector2());
		const uint32_t n_plane = g.create_node(pg::VoxelGraphFunction::NODE_SDF_PLANE, Vector2());
		const uint32_t n_out = g.create_node(pg::VoxelGraphFunction::NODE_OUTPUT_SDF, Vector2());
		g.add_connection(n_in_y, 0, n_plane, 0);
		g.set_node_default_input(n_plane, 1, 10.f);
		g.add_connection(n_plane, 0, n_out, 0);
		ZN_TEST_ASSERT(generator->compile(false).success);
	}
	Ref<VoxelMesherTransvoxel> mesher;
	mesher.instantiate();
	Ref<VoxelInstanceGenerator> instance_generator =
			geometry_seeding::make_generator(VoxelInstanceGenerator::EMIT_FROM_FACES, 0.01f);

	const Vector3i block_position(1, 0, -2);
	const int mesh_block_size = 32;
	const int lod_index = 2;
	const int layer_id = 5;

	// The separate steps
	StdVector<Transform3f> expected;
	{
		const int min_padding = mesher->get_minimum_padding();
		const Vector3i padded_size =
				Vector3iUtil::create(mesh_block_size + min_padding + static_cast<int>(mesher->get_maximum_padding()));
		const Vector3i origin = block_position * (mesh_block_size << lod_index);
		const VoxelFormat format;
		VoxelBuffer voxels(VoxelBuffer::ALLOCATOR_DEFAULT);
		voxels.create(padded_size, &format);
		VoxelGenerator::VoxelQueryData query{ voxels,
											  origin - Vector3iUtil::create(min_padding << lod_index),
											  lod_index };
		generator->generate_block(query);
		const VoxelMesher::Input input{ voxels, generator.ptr(), origin, lod_index, false, false, false };
		VoxelMesher::Output output;
		mesher->build(output, input);
		ZN_TEST_ASSERT(output.surfaces.size() == 1);
		instance_generator->generate_transforms(
				expected,
				block_position,
				lod_index,
				layer_id,
				output.surfaces[0].arrays,
				-1,
				-1,
				UP_MODE_POSITIVE_Y,
				0xff,
				128.f,
				generator
		);
		ZN_TEST_ASSERT(expected.size() > 10);
	}

	struct L {
		static TypedArray<Transform3D> call(
				VoxelInstanceGenerator &instance_generator,
				const Variant &generator,
				const Variant &mesher,
				Vector3i position
		) {
			TypedArray<Transform3D> transforms;
			const Variant error = instance_generator.call(
					"generate_block_transforms",
					transforms,
					generator,
					mesher,
					position,
					32,
					2,
					5,
					int(UP_MODE_POSITIVE_Y)
			);
			ZN_TEST_ASSERT(int(error) == OK);
			return transforms;
		}

		static void assert_equal(const TypedArray<Transform3D> &actual, const StdVector<Transform3f> &expected) {
			ZN_TEST_ASSERT(actual.size() == static_cast<int>(expected.size()));
			for (unsigned int i = 0; i < expected.size(); ++i) {
				ZN_TEST_ASSERT(Transform3D(actual[i]) == to_transform3(expected[i]));
			}
		}
	};

	L::assert_equal(L::call(**instance_generator, generator, mesher, block_position), expected);

	// Same result from a thread
	struct Context {
		VoxelInstanceGenerator *instance_generator;
		Variant generator;
		Variant mesher;
		Vector3i position;
		TypedArray<Transform3D> result;
	};
	Context context{ instance_generator.ptr(), generator, mesher, block_position, TypedArray<Transform3D>() };
	Thread thread;
	thread.start(
			[](void *userdata) {
				Context &c = *static_cast<Context *>(userdata);
				c.result = L::call(*c.instance_generator, c.generator, c.mesher, c.position);
			},
			&context
	);
	thread.wait_to_finish();
	L::assert_equal(context.result, expected);

	// A block of air only is not meshed
	StdVector<Transform3f> transforms;
	bool meshed = true;
	const Error error = instance_generator->generate_block_transforms(
			transforms,
			generator,
			mesher,
			Vector3i(1, 3, -2),
			mesh_block_size,
			lod_index,
			layer_id,
			UP_MODE_POSITIVE_Y,
			&meshed
	);
	ZN_TEST_ASSERT(error == OK);
	ZN_TEST_ASSERT(!meshed);
	ZN_TEST_ASSERT(transforms.size() == 0);
#endif
}

} // namespace zylann::voxel::tests
