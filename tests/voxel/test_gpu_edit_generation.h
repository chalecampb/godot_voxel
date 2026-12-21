#ifndef VOXEL_TEST_GPU_EDIT_GENERATION_H
#define VOXEL_TEST_GPU_EDIT_GENERATION_H

namespace zylann::voxel::tests {

// Edit-block generation (`VoxelData::pre_generate_box`) on the GPU path, and its CPU fallback.
void test_gpu_edit_generation_falls_back_to_cpu_without_gpu_path();
void test_gpu_edit_wait_registry_cancel_wakes_and_flags();
#ifdef VOXEL_ENABLE_GPU
void test_gpu_edit_generation_matches_cpu_at_lod_0_1_2();
void test_gpu_runner_drops_cancelled_tasks();
void test_gpu_edit_generation_cancel_does_not_wait_for_queue();
#if defined(VOXEL_ENABLE_MESH_SDF) && defined(VOXEL_ENABLE_MODIFIERS)
void test_gpu_edit_generation_mesh_modifier_matches_cpu();
#endif
#endif

} // namespace zylann::voxel::tests

#endif // VOXEL_TEST_GPU_EDIT_GENERATION_H
