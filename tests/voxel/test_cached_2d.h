#ifndef VOXEL_TESTS_CACHED_2D_H
#define VOXEL_TESTS_CACHED_2D_H

namespace zylann::voxel::tests {

void test_cached_2d_cache_levels_follow_the_function();
void test_cached_2d_cache_finest_level_halves_the_error_at_a_step();
void test_cached_2d_cache_global_stats_count_tiles();
void test_cached_2d_cache_never_evaluates_a_position_twice_in_a_tile();
void test_cached_2d_cache_exact_at_whole_metres();
void test_cached_2d_cache_stays_within_tolerance();
void test_cached_2d_cache_tile_edges_are_continuous();
void test_cached_2d_cache_is_deterministic();
void test_cached_2d_cache_memory_is_bounded();
void test_cached_2d_cache_keeps_recently_used_tiles();
void test_cached_2d_cache_builds_each_tile_once_across_threads();
void test_cached_2d_cache_smooth_tiles_are_cheap();
void test_cached_2d_cache_range_is_sound();
void test_cached_2d_cache_range_rejects_non_finite_values();
void test_cached_2d_cache_non_finite_inputs();
void test_cached_2d_cache_rejects_invalid_parameters();

void test_cached_2d_node_exact_at_whole_metres();
void test_cached_2d_node_stays_within_tolerance();
void test_cached_2d_node_uses_the_cache_only_up_to_max_cached_lod();
void test_cached_2d_node_max_cached_lod_zero_and_eight();
void test_cached_2d_node_range_is_sound_at_every_lod();
void test_cached_2d_node_rejects_invalid_setup();
void test_cached_2d_node_reports_inner_compile_error();
void test_cached_2d_node_recompile_applies_function_edit();
void test_cached_2d_node_rejects_cycles();
void test_cached_2d_node_save_load();
void test_cached_2d_node_range_is_sound();
void test_cached_2d_node_multiple_and_constant();
void test_cached_2d_node_block_order_independent();
void test_voxel_graph_lod_hook_keeps_results_without_cached_2d();
#ifdef VOXEL_ENABLE_GPU
void test_cached_2d_node_shader_equals_function_expansion();
void test_cached_2d_node_shader_inside_function();
#endif

} // namespace zylann::voxel::tests

#endif // VOXEL_TESTS_CACHED_2D_H
