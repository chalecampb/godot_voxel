#include "test_modifier_uniform_block.h"
#include "../../constants/voxel_constants.h"
#include "../../generators/generate_broad_block.h"
#include "../../generators/voxel_generator.h"
#include "../../modifiers/godot/voxel_modifier_gd.h"
#include "../../modifiers/voxel_modifier_sphere.h"
#include "../../modifiers/voxel_modifier_stack.h"
#include "../../storage/voxel_buffer.h"
#include "../../util/math/conv.h"
#include "../../util/testing/test_macros.h"

namespace zylann::voxel::tests {

namespace {

// Reports every block as uniformly solid in the broad phase, like a generator with solid ground at depth.
// Full generation produces the same solid blocks.
class SolidUniformGenerator : public VoxelGenerator {
	GDCLASS(SolidUniformGenerator, VoxelGenerator)
public:
	int broad_calls = 0;
	int full_calls = 0;

	bool generate_broad_block(VoxelQueryData input) override {
		++broad_calls;
		input.voxel_buffer.fill_f(constants::SDF_FAR_INSIDE, VoxelBuffer::CHANNEL_SDF);
		return true;
	}

	Result generate_block(VoxelQueryData input) override {
		++full_calls;
		input.voxel_buffer.fill_f(constants::SDF_FAR_INSIDE, VoxelBuffer::CHANNEL_SDF);
		return Result();
	}
};

constexpr int BLOCK_SIZE = 16;

VoxelModifierSphere *add_sphere(VoxelModifierStack &stack, const Vector3 center, const float radius) {
	VoxelModifierSphere *sphere = stack.add_modifier<VoxelModifierSphere>(stack.allocate_id());
	sphere->set_operation(VoxelModifierSdf::OP_SUBTRACT);
	sphere->set_radius(radius);
	Transform3D t;
	t.origin = center;
	sphere->set_transform(t);
	return sphere;
}

} // namespace

// Requirements: WRLD-11, WRLD-21, WRLD-08
void test_modifier_applies_over_uniform_block() {
	Ref<SolidUniformGenerator> generator;
	generator.instantiate();

	VoxelModifierStack stack;
	add_sphere(stack, Vector3(8, 8, 8), 4.f);

	VoxelBuffer voxels(VoxelBuffer::ALLOCATOR_DEFAULT);
	voxels.create(BLOCK_SIZE, BLOCK_SIZE, BLOCK_SIZE);
	const AABB aabb(Vector3(), Vector3(BLOCK_SIZE, BLOCK_SIZE, BLOCK_SIZE));
	VoxelGenerator::VoxelQueryData query{ voxels, Vector3i(), 0 };

	// A modifier intersects the block, so the uniform shortcut must not be taken
	const bool shortcut = generate_broad_block_if_unmodified(*generator.ptr(), query, &stack, aabb);
	ZN_TEST_ASSERT(shortcut == false);

	// The normal generation path (CPU reference) then produces solid voxels with the carve applied
	generator->generate_block(query);
	stack.apply(voxels, aabb);

	ZN_TEST_ASSERT(voxels.get_voxel_f(8, 8, 8, VoxelBuffer::CHANNEL_SDF) > 0.f);
	ZN_TEST_ASSERT(voxels.get_voxel_f(0, 0, 0, VoxelBuffer::CHANNEL_SDF) < 0.f);
	ZN_TEST_ASSERT(voxels.get_voxel_f(15, 15, 15, VoxelBuffer::CHANNEL_SDF) < 0.f);
}

// Requirements: WRLD-11, WRLD-21, WRLD-08
void test_modifier_uniform_block_shortcut_kept_without_modifier() {
	Ref<SolidUniformGenerator> generator;
	generator.instantiate();

	const AABB aabb(Vector3(), Vector3(BLOCK_SIZE, BLOCK_SIZE, BLOCK_SIZE));

	{
		// No stack at all
		VoxelBuffer voxels(VoxelBuffer::ALLOCATOR_DEFAULT);
		voxels.create(BLOCK_SIZE, BLOCK_SIZE, BLOCK_SIZE);
		VoxelGenerator::VoxelQueryData query{ voxels, Vector3i(), 0 };
		ZN_TEST_ASSERT(generate_broad_block_if_unmodified(*generator.ptr(), query, nullptr, aabb) == true);
		ZN_TEST_ASSERT(voxels.get_voxel_f(8, 8, 8, VoxelBuffer::CHANNEL_SDF) < 0.f);
	}
	{
		// Empty stack, and a stack whose only modifier is far from the block
		VoxelModifierStack stack;
		VoxelBuffer voxels(VoxelBuffer::ALLOCATOR_DEFAULT);
		voxels.create(BLOCK_SIZE, BLOCK_SIZE, BLOCK_SIZE);
		VoxelGenerator::VoxelQueryData query{ voxels, Vector3i(), 0 };
		ZN_TEST_ASSERT(generate_broad_block_if_unmodified(*generator.ptr(), query, &stack, aabb) == true);

		add_sphere(stack, Vector3(200, 200, 200), 4.f);
		ZN_TEST_ASSERT(stack.has_modifier_in_area(aabb) == false);
		ZN_TEST_ASSERT(generate_broad_block_if_unmodified(*generator.ptr(), query, &stack, aabb) == true);
		ZN_TEST_ASSERT(generator->broad_calls == 3);
		ZN_TEST_ASSERT(generator->full_calls == 0);
	}
}

// Requirements: WRLD-11, WRLD-21
void test_modifier_invalidation_box_contains_fractional_aabb() {
	const AABB samples[] = {
		AABB(Vector3(1.5, 2.25, 3.75), Vector3(2.5, 4.5, 1.25)),
		AABB(Vector3(-3.5, -0.25, 10.75), Vector3(0.5, 7.75, 3.5)),
		AABB(Vector3(4, 5, 6), Vector3(2, 3, 4)), // Integer-aligned
	};
	for (const AABB &aabb : samples) {
		const Box3i box = godot::get_modifier_invalidation_box(aabb);
		const Vector3 box_min = to_vec3(box.position);
		const Vector3 box_max = to_vec3(box.position + box.size);
		const Vector3 aabb_max = aabb.position + aabb.size;
		ZN_TEST_ASSERT(box_min.x <= aabb.position.x && box_min.y <= aabb.position.y && box_min.z <= aabb.position.z);
		ZN_TEST_ASSERT(box_max.x >= aabb_max.x && box_max.y >= aabb_max.y && box_max.z >= aabb_max.z);
	}
}

namespace {

// Deep solid terrain with non-integer slopes, so every voxel has a different value. Deep solid means a subtractive
// sphere changes every voxel of its AABB, including voxels that a clipped box would miss.
float plain_terrain_sdf(const Vector3 p) {
	return 0.31f * p.x - 0.23f * p.y + 0.17f * p.z - 30.3f;
}

// Stored int16 SDF step of a voxel of a 16-bit SDF channel.
int stored_sdf_step(const VoxelBuffer &voxels, const int x, const int y, const int z) {
	return int16_t(uint16_t(voxels.get_voxel(x, y, z, VoxelBuffer::CHANNEL_SDF)));
}

} // namespace

// The sphere's AABB is 1.25 radii around its centre: with centre 8.35 and radius 2.2 it runs from 5.6 to 11.1. The
// fractional parts add up to more than one on each axis, so the high-face voxel 11 is outside a box that is clipped
// from ceil(size) instead of ceil(max).
// Requirements: WRLD-11, WRLD-21
void test_modifier_stack_applies_to_fractional_high_face() {
	VoxelModifierStack stack;
	VoxelModifierSphere *sphere = add_sphere(stack, Vector3(8.35, 8.35, 8.35), 2.2f);
	sphere->set_operation(VoxelModifierSdf::OP_SUBTRACT);
	const AABB aabb(Vector3(), Vector3(BLOCK_SIZE, BLOCK_SIZE, BLOCK_SIZE));

	// The blocks are 16-bit like generated blocks, so the expected values are quantized the same way.
	VoxelBuffer generated(VoxelBuffer::ALLOCATOR_DEFAULT);
	generated.create(BLOCK_SIZE, BLOCK_SIZE, BLOCK_SIZE);
	generated.set_channel_depth(VoxelBuffer::CHANNEL_SDF, VoxelBuffer::DEPTH_16_BIT);
	VoxelBuffer expected(VoxelBuffer::ALLOCATOR_DEFAULT);
	expected.create(BLOCK_SIZE, BLOCK_SIZE, BLOCK_SIZE);
	expected.set_channel_depth(VoxelBuffer::CHANNEL_SDF, VoxelBuffer::DEPTH_16_BIT);

	unsigned int changed = 0;
	for (int z = 0; z < BLOCK_SIZE; ++z) {
		for (int y = 0; y < BLOCK_SIZE; ++y) {
			for (int x = 0; x < BLOCK_SIZE; ++x) {
				// Voxel (x, y, z) is sampled at its integer corner, as the block generation path does with `aabb`.
				const float plain = plain_terrain_sdf(Vector3(x, y, z));
				generated.set_voxel_f(plain, x, y, z, VoxelBuffer::CHANNEL_SDF);
				float sdf = plain;
				stack.apply(sdf, Vector3f(float(x), float(y), float(z)));
				expected.set_voxel_f(sdf, x, y, z, VoxelBuffer::CHANNEL_SDF);
				if (sdf != plain) {
					++changed;
				}
			}
		}
	}
	// The modifier must change voxels, otherwise the comparison below proves nothing.
	ZN_TEST_ASSERT(changed > 0);

	stack.apply(generated, aabb);

	// Every voxel of the block must match the plain value passed through the stack, within one int16 step.
	for (int z = 0; z < BLOCK_SIZE; ++z) {
		for (int y = 0; y < BLOCK_SIZE; ++y) {
			for (int x = 0; x < BLOCK_SIZE; ++x) {
				const int error = Math::abs(
						stored_sdf_step(generated, x, y, z) - stored_sdf_step(expected, x, y, z)
				);
				ZN_TEST_ASSERT_MSG(error <= 1, "fractional high face");
			}
		}
	}
}

} // namespace zylann::voxel::tests
