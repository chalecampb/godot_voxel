#include "test_modifier_uniform_block.h"
#include "../../constants/voxel_constants.h"
#include "../../generators/generate_broad_block.h"
#include "../../generators/voxel_generator.h"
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

} // namespace zylann::voxel::tests
