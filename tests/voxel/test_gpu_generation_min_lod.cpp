#include "test_gpu_generation_min_lod.h"
#include "../../constants/voxel_constants.h"
#include "../../terrain/variable_lod/voxel_lod_terrain.h"
#include "../../terrain/variable_lod/voxel_lod_terrain_update_data.h"
#include "../../util/testing/test_macros.h"

namespace zylann::voxel::tests {

// With the option at its default, a terrain that generates on the GPU does so at every LOD, and a terrain that does not
// never does: behaviour is unchanged.
// Requirements: WRLD-36
void test_gpu_generation_min_lod_default_routes_every_lod_like_before() {
	VoxelLodTerrainUpdateData::Settings settings;
	ZN_TEST_ASSERT(settings.generator_gpu_min_lod == 0);

	settings.generator_use_gpu = false;
	for (unsigned int lod = 0; lod <= constants::MAX_LOD; ++lod) {
		ZN_TEST_ASSERT(!settings.should_generate_on_gpu(lod));
	}

	settings.generator_use_gpu = true;
	for (unsigned int lod = 0; lod <= constants::MAX_LOD; ++lod) {
		ZN_TEST_ASSERT(settings.should_generate_on_gpu(lod));
	}
}

// Blocks below the minimum LOD use the CPU generator task, the others use the GPU task. The choice depends only on the
// LOD of the block, and never turns the GPU on for a terrain that has it off.
// Requirements: WRLD-36
void test_gpu_generation_min_lod_splits_generation_by_lod() {
	VoxelLodTerrainUpdateData::Settings settings;
	settings.generator_use_gpu = true;

	settings.generator_gpu_min_lod = 2;
	ZN_TEST_ASSERT(!settings.should_generate_on_gpu(0));
	ZN_TEST_ASSERT(!settings.should_generate_on_gpu(1));
	for (unsigned int lod = 2; lod <= constants::MAX_LOD; ++lod) {
		ZN_TEST_ASSERT(settings.should_generate_on_gpu(lod));
	}

	settings.generator_gpu_min_lod = 1;
	ZN_TEST_ASSERT(!settings.should_generate_on_gpu(0));
	ZN_TEST_ASSERT(settings.should_generate_on_gpu(1));

	// Above every LOD of the terrain: everything stays on the CPU
	settings.generator_gpu_min_lod = constants::MAX_LOD;
	for (unsigned int lod = 0; lod < constants::MAX_LOD; ++lod) {
		ZN_TEST_ASSERT(!settings.should_generate_on_gpu(lod));
	}

	settings.generator_use_gpu = false;
	settings.generator_gpu_min_lod = 2;
	for (unsigned int lod = 0; lod <= constants::MAX_LOD; ++lod) {
		ZN_TEST_ASSERT(!settings.should_generate_on_gpu(lod));
	}
}

#ifdef VOXEL_ENABLE_GPU
// Requirements: WRLD-36
void test_gpu_generation_min_lod_property_of_lod_terrain() {
	VoxelLodTerrain *terrain = memnew(VoxelLodTerrain);
	ZN_TEST_ASSERT(terrain->get_generator_gpu_min_lod() == 0);
	ZN_TEST_ASSERT(int(terrain->get("gpu_generation_min_lod")) == 0);

	terrain->set_generator_gpu_min_lod(2);
	ZN_TEST_ASSERT(terrain->get_generator_gpu_min_lod() == 2);
	terrain->set("gpu_generation_min_lod", 3);
	ZN_TEST_ASSERT(terrain->get_generator_gpu_min_lod() == 3);

	// Values outside the LOD range are clamped
	terrain->set_generator_gpu_min_lod(-5);
	ZN_TEST_ASSERT(terrain->get_generator_gpu_min_lod() == 0);
	terrain->set_generator_gpu_min_lod(1000);
	ZN_TEST_ASSERT(terrain->get_generator_gpu_min_lod() == int(constants::MAX_LOD));

	memdelete(terrain);
}
#endif

} // namespace zylann::voxel::tests
