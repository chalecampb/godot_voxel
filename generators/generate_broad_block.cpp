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
	return generator.generate_broad_block(query);
}

} // namespace zylann::voxel
