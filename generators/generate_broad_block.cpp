#include "generate_broad_block.h"
#ifdef VOXEL_ENABLE_MODIFIERS
#include "../modifiers/voxel_modifier_stack.h"
#endif

namespace zylann::voxel {

bool generate_broad_block_if_unmodified(
		VoxelGenerator &generator,
		VoxelGenerator::VoxelQueryData query,
		const VoxelModifierStack *modifiers,
		const AABB aabb_voxels
) {
#ifdef VOXEL_ENABLE_MODIFIERS
	// Modifiers are applied by full generation only. A modifier touching this block can change a uniform result.
	if (modifiers != nullptr && modifiers->has_modifier_in_area(aabb_voxels)) {
		return false;
	}
#endif
	return generator.generate_broad_block(query);
}

} // namespace zylann::voxel
