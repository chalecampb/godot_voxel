#include "tests.h"
#include "../util/profiling.h"
#include "../util/testing/test_options.h"

#include "util/test_box3i.h"
#include "util/test_container_funcs.h"
#include "util/test_expression_parser.h"
#include "util/test_flat_map.h"
#include "util/test_island_finder.h"
#include "util/test_math_funcs.h"
#include "util/test_noise.h"
#include "util/test_slot_map.h"
#include "util/test_spatial_lock.h"
#include "util/test_string_funcs.h"
#include "util/test_threaded_task_runner.h"

#include "voxel/test_block_serializer.h"
#include "voxel/test_collision_block_publication.h"
#include "voxel/test_cached_2d.h"
#include "voxel/test_sampled_range_2d.h"
#include "voxel/test_curve_range.h"
#include "voxel/test_cell_noise_nodes.h"
#include "voxel/test_plane_envelope_node.h"
#include "voxel/test_hash_value_noise.h"
#include "voxel/test_debug_sample_gpu.h"
#include "voxel/test_edition_funcs.h"
#include "voxel/test_first_load_requeue.h"
#include "voxel/test_lod_mesh_update_scheduling.h"
#include "voxel/test_instancer_exclusion.h"
#include "voxel/test_instancer_query_transforms.h"
#include "voxel/test_multimesh_instance_decode.h"
#include "voxel/test_first_load_requeue.h"
#include "voxel/test_gpu_edit_generation.h"
#include "voxel/test_gpu_generation_min_lod.h"
#include "voxel/test_octree.h"
#include "voxel/test_raycast.h"
#include "voxel/test_region_file.h"
#include "voxel/test_storage_funcs.h"
#include "voxel/test_task_priority_lod.h"
#include "voxel/test_voxel_buffer.h"
#include "voxel/test_voxel_data_lod_cascade.h"
#include "voxel/test_voxel_data_map.h"
#include "voxel/test_voxel_graph.h"
#include "voxel/test_instancer_conversion.h"
#include "voxel/test_voxel_instancer.h"
#include "voxel/test_task_priority_lod.h"
#include "voxel/test_voxel_mesher_cubes.h"

#ifdef VOXEL_ENABLE_SMOOTH_MESHING
#include "voxel/test_transvoxel.h"
#ifdef VOXEL_ENABLE_GPU
#include "voxel/test_detail_rendering_gpu.h"
#endif
#endif

#ifdef VOXEL_ENABLE_FAST_NOISE_2
#include "fast_noise_2/test_fast_noise_2.h"
#endif

#ifdef VOXEL_ENABLE_SQLITE
#include "voxel/test_stream_sqlite.h"
#endif

#ifdef VOXEL_ENABLE_MESH_SDF
#include "voxel/test_mesh_sdf.h"
#endif

#ifdef VOXEL_ENABLE_MODIFIERS
#include "voxel/test_modifier_boxes.h"
#include "voxel/test_modifier_uniform_block.h"
#endif

namespace zylann::voxel::tests {

#define VOXEL_TEST(fname)                                                                                              \
	if (options.can_run_print(#fname)) {                                                                               \
		ZN_PROFILE_SCOPE_NAMED(#fname);                                                                                \
		fname();                                                                                                       \
	}

void run_voxel_tests(const testing::TestOptions &options) {
	print_line("------------ Voxel tests begin -------------");

	using namespace zylann::tests;

	// LOD cascade tests run first: a later test that aborts the process would otherwise hide them.
	VOXEL_TEST(test_voxel_data_lod_cascade_defers_until_parent_loaded);
	VOXEL_TEST(test_voxel_data_lod_cascade_multiple_edits_collapse);
	VOXEL_TEST(test_voxel_data_lod_cascade_chain_to_lod2);
	VOXEL_TEST(test_voxel_data_lod_cascade_immediate_when_parent_loaded);
	VOXEL_TEST(test_voxel_data_lod_cascade_drops_entry_when_source_unloaded);
	VOXEL_TEST(test_voxel_data_lod_cascade_reset_clears);
	VOXEL_TEST(test_gpu_edit_generation_falls_back_to_cpu_without_gpu_path);
	VOXEL_TEST(test_gpu_edit_wait_registry_cancel_wakes_and_flags);
#ifdef VOXEL_ENABLE_GPU
	VOXEL_TEST(test_gpu_edit_generation_matches_cpu_at_lod_0_1_2);
	VOXEL_TEST(test_gpu_runner_drops_cancelled_tasks);
	VOXEL_TEST(test_gpu_edit_generation_cancel_does_not_wait_for_queue);
#if defined(VOXEL_ENABLE_MESH_SDF) && defined(VOXEL_ENABLE_MODIFIERS)
	VOXEL_TEST(test_gpu_edit_generation_mesh_modifier_matches_cpu);
#endif
#endif
	VOXEL_TEST(test_voxel_data_lod_cascade_recascades_after_parent_unloaded);
	VOXEL_TEST(test_voxel_data_lod_cascade_resumes_into_parent_without_voxels);
	VOXEL_TEST(test_voxel_data_lod_cascade_drops_entry_when_source_reloaded_without_voxels);

	VOXEL_TEST(test_wrap);
	VOXEL_TEST(test_int32_to_string_base10);
	VOXEL_TEST(test_string_base10_to_int32);
	VOXEL_TEST(test_voxel_buffer_metadata);
	VOXEL_TEST(test_voxel_buffer_metadata_gd);
	VOXEL_TEST(test_voxel_buffer_paste_masked);
	VOXEL_TEST(test_voxel_buffer_paste_masked_metadata);
	VOXEL_TEST(test_voxel_buffer_paste_masked_metadata_oob);
	VOXEL_TEST(test_image_range_grid);
	VOXEL_TEST(test_box3i_intersects);
	VOXEL_TEST(test_box3i_for_inner_outline);
	VOXEL_TEST(test_voxel_data_map_paste_fill);
	VOXEL_TEST(test_voxel_data_map_paste_mask);
	VOXEL_TEST(test_voxel_data_map_paste_dst_mask);
	VOXEL_TEST(test_voxel_data_map_copy);
	VOXEL_TEST(test_encode_weights_packed_u16);
	VOXEL_TEST(test_copy_3d_region_zxy);
	VOXEL_TEST(test_voxel_graph_invalid_connection);
	VOXEL_TEST(test_debug_sample_gpu_input_y);
	VOXEL_TEST(test_debug_sample_gpu_curve_matches_cpu);
	VOXEL_TEST(test_debug_sample_gpu_empty_input);
	VOXEL_TEST(test_debug_sample_gpu_multiple_work_groups);
	VOXEL_TEST(test_debug_sample_gpu_off_render_thread);
	VOXEL_TEST(test_debug_sample_gpu_work_group_limit);
	VOXEL_TEST(test_voxel_graph_generator_default_graph_compilation);
	VOXEL_TEST(test_voxel_graph_sphere_on_plane);
	VOXEL_TEST(test_hash_value_noise_lattice_matches_integer_reference);
	VOXEL_TEST(test_hash_value_noise_derivatives_match_finite_difference);
	VOXEL_TEST(test_hash_value_noise_corner_range);
	VOXEL_TEST(test_hash_value_noise_graph_evaluates_outputs);
	VOXEL_TEST(test_hash_value_noise_node_range);
	VOXEL_TEST(test_hash_value_noise_shader_generation);
	VOXEL_TEST(test_slope_cell_noise_zero_slope);
	VOXEL_TEST(test_slope_cell_noise_matches_reference);
	VOXEL_TEST(test_slope_cell_noise_batch_independent);
	VOXEL_TEST(test_slope_cell_noise_range_contains_samples);
	VOXEL_TEST(test_slope_cell_noise_rejects_invalid_params);
	VOXEL_TEST(test_slope_cell_noise_shader);
	VOXEL_TEST(test_hash_cellular_zero_jitter);
	VOXEL_TEST(test_hash_cellular_matches_reference);
	VOXEL_TEST(test_hash_cellular_batch_independent);
	VOXEL_TEST(test_hash_cellular_range_contains_samples);
	VOXEL_TEST(test_hash_cellular_rejects_invalid_params);
	VOXEL_TEST(test_hash_cellular_shader);
VOXEL_TEST(test_plane_envelope_two_peaks);
VOXEL_TEST(test_plane_envelope_gradients_hand_computed);
VOXEL_TEST(test_plane_envelope_plane_tie);
VOXEL_TEST(test_plane_envelope_peak_tie);
VOXEL_TEST(test_plane_envelope_empty_gives_floor);
VOXEL_TEST(test_plane_envelope_batch_independent);
VOXEL_TEST(test_plane_envelope_range_contains_samples);
VOXEL_TEST(test_plane_envelope_rejects_invalid_params);
VOXEL_TEST(test_plane_envelope_shader_rejects_zero_planes);
VOXEL_TEST(test_plane_envelope_save_load);
VOXEL_TEST(test_plane_envelope_shader);
	VOXEL_TEST(test_hash_2d_node_matches_reference);
	VOXEL_TEST(test_hash_2d_node_range);
	VOXEL_TEST(test_hash_2d_node_shader_generation);
	VOXEL_TEST(test_sampled_range_2d_values_equal_the_inlined_function);
	VOXEL_TEST(test_sampled_range_2d_range_is_sampled_values_plus_margin);
	VOXEL_TEST(test_sampled_range_2d_range_covers_both_ends_of_y);
	VOXEL_TEST(test_sampled_range_2d_falls_back_to_range_analysis);
	VOXEL_TEST(test_sampled_range_2d_is_thread_safe);
	VOXEL_TEST(test_sampled_range_2d_rejects_empty_blocks_only);
	VOXEL_TEST(test_sampled_range_2d_rejects_invalid_setup);
#ifdef VOXEL_ENABLE_GPU
	VOXEL_TEST(test_sampled_range_2d_shader_equals_function_expansion);
#endif
	VOXEL_TEST(test_cached_2d_cache_levels_follow_the_function);
	VOXEL_TEST(test_cached_2d_cache_finest_level_halves_the_error_at_a_step);
	VOXEL_TEST(test_cached_2d_cache_global_stats_count_tiles);
	VOXEL_TEST(test_cached_2d_cache_never_evaluates_a_position_twice_in_a_tile);
VOXEL_TEST(test_cached_2d_cache_exact_at_whole_metres);
	VOXEL_TEST(test_cached_2d_cache_stays_within_tolerance);
	VOXEL_TEST(test_cached_2d_cache_tile_edges_are_continuous);
	VOXEL_TEST(test_cached_2d_cache_is_deterministic);
	VOXEL_TEST(test_cached_2d_cache_memory_is_bounded);
	VOXEL_TEST(test_cached_2d_cache_keeps_recently_used_tiles);
	VOXEL_TEST(test_cached_2d_cache_builds_each_tile_once_across_threads);
	VOXEL_TEST(test_cached_2d_cache_smooth_tiles_are_cheap);
	VOXEL_TEST(test_cached_2d_cache_range_is_sound);
	VOXEL_TEST(test_cached_2d_cache_range_rejects_non_finite_values);
	VOXEL_TEST(test_cached_2d_cache_non_finite_inputs);
	VOXEL_TEST(test_cached_2d_cache_rejects_invalid_parameters);
	VOXEL_TEST(test_cached_2d_node_exact_at_whole_metres);
	VOXEL_TEST(test_cached_2d_node_stays_within_tolerance);
	VOXEL_TEST(test_cached_2d_node_uses_the_cache_only_up_to_max_cached_lod);
	VOXEL_TEST(test_cached_2d_node_max_cached_lod_zero_and_eight);
	VOXEL_TEST(test_cached_2d_node_range_is_sound_at_every_lod);
	VOXEL_TEST(test_cached_2d_node_rejects_invalid_setup);
	VOXEL_TEST(test_cached_2d_node_reports_inner_compile_error);
	VOXEL_TEST(test_cached_2d_node_recompile_applies_function_edit);
	VOXEL_TEST(test_cached_2d_node_rejects_cycles);
	VOXEL_TEST(test_cached_2d_node_save_load);
	VOXEL_TEST(test_cached_2d_node_range_is_sound);
	VOXEL_TEST(test_cached_2d_node_multiple_and_constant);
	VOXEL_TEST(test_cached_2d_node_block_order_independent);
	VOXEL_TEST(test_voxel_graph_lod_hook_keeps_results_without_cached_2d);
#ifdef VOXEL_ENABLE_GPU
	VOXEL_TEST(test_cached_2d_node_shader_equals_function_expansion);
	VOXEL_TEST(test_cached_2d_node_shader_inside_function);
#endif
	VOXEL_TEST(test_voxel_graph_clamp_simplification);
	VOXEL_TEST(test_voxel_graph_generator_expressions);
	VOXEL_TEST(test_voxel_graph_generator_expressions_2);
	VOXEL_TEST(test_voxel_graph_generator_texturing);
	VOXEL_TEST(test_voxel_graph_equivalence_merging);
	VOXEL_TEST(test_voxel_graph_generate_block_with_input_sdf);
	VOXEL_TEST(test_voxel_graph_functions_pass_through);
	VOXEL_TEST(test_voxel_graph_functions_nested_pass_through);
	VOXEL_TEST(test_voxel_graph_functions_autoconnect);
	VOXEL_TEST(test_voxel_graph_functions_io_mismatch);
	VOXEL_TEST(test_voxel_graph_functions_misc);
#ifdef VOXEL_ENABLE_GPU
	VOXEL_TEST(test_voxel_graph_issue461);
#endif
	VOXEL_TEST(test_voxel_graph_fuzzing);
#ifdef VOXEL_ENABLE_FAST_NOISE_2
	VOXEL_TEST(test_voxel_graph_issue427);
#ifdef TOOLS_ENABLED
	VOXEL_TEST(test_voxel_graph_hash);
#endif
#endif
#ifdef VOXEL_ENABLE_GPU
	VOXEL_TEST(test_voxel_graph_issue471);
#endif
	VOXEL_TEST(test_voxel_graph_unused_single_texture_output);
	VOXEL_TEST(test_voxel_graph_spots2d_optimized_execution_map);
	VOXEL_TEST(test_voxel_graph_unused_inner_output);
	VOXEL_TEST(test_voxel_graph_function_execute);
	VOXEL_TEST(test_voxel_graph_image);
	VOXEL_TEST(test_voxel_graph_many_weight_outputs);
	VOXEL_TEST(test_voxel_graph_many_subdivisions);
	VOXEL_TEST(test_voxel_graph_non_square_image);
	VOXEL_TEST(test_voxel_graph_empty_image);
	VOXEL_TEST(test_voxel_graph_4_default_weights);
	VOXEL_TEST(test_island_finder);
	VOXEL_TEST(test_unordered_remove_if);
	VOXEL_TEST(test_instance_data_serialization);
	VOXEL_TEST(test_instancer_near_mesh_neighborhood_selection);
	VOXEL_TEST(test_transform_3d_array_zxy);
	VOXEL_TEST(test_gpu_generation_min_lod_default_routes_every_lod_like_before);
	VOXEL_TEST(test_gpu_generation_min_lod_splits_generation_by_lod);
#ifdef VOXEL_ENABLE_GPU
	VOXEL_TEST(test_gpu_generation_min_lod_property_of_lod_terrain);
#endif
	VOXEL_TEST(test_octree_update);
	VOXEL_TEST(test_octree_find_in_box);
	VOXEL_TEST(test_get_curve_monotonic_sections);
	VOXEL_TEST(test_lod_mesh_update_scheduling_requested_collision_only);
	VOXEL_TEST(test_lod_mesh_update_scheduling_requested_visual_only);
	VOXEL_TEST(test_lod_mesh_update_scheduling_requested_without_demand_stays_parked);
	VOXEL_TEST(test_lod_mesh_update_scheduling_active_only_preserves_inactive_demand);
	VOXEL_TEST(test_lod_mesh_update_scheduling_default_active_block);
	VOXEL_TEST(test_lod_mesh_update_scheduling_not_sent_is_deduplicated);
	VOXEL_TEST(test_lod_mesh_update_scheduling_never_realized_stays_parked);
	VOXEL_TEST(test_voxel_buffer_create);
	VOXEL_TEST(test_block_serializer);
	VOXEL_TEST(test_edited_block_awaiting_first_load_is_requeued);
	VOXEL_TEST(test_unloaded_or_inactive_block_is_not_requeued_by_first_load_rule);
	VOXEL_TEST(test_collision_block_publication_default_and_queued_work);
	VOXEL_TEST(test_collision_block_publication_rejects_zero_and_wrong_tickets);
	VOXEL_TEST(test_collision_block_publication_exact_empty_and_duplicate);
	VOXEL_TEST(test_collision_block_publication_exact_body_after_completion);
	VOXEL_TEST(test_collision_block_publication_edit_invalidates_late_completion);
	VOXEL_TEST(test_collision_block_publication_clear_and_reuse);
	VOXEL_TEST(test_collision_block_publication_preserves_unaffected_block);
	VOXEL_TEST(test_collision_request_tickets_are_positive_and_per_volume);
	VOXEL_TEST(test_collision_request_ticket_sequence_survives_publication_clear);
	VOXEL_TEST(test_collision_request_ticket_defaults_on_task_and_output);
VOXEL_TEST(test_collision_block_result_selection_preserves_current_over_stale_arrival);
VOXEL_TEST(test_collision_segment_coverage_closed_intersections);
VOXEL_TEST(test_collision_segment_coverage_rejects_invalid_and_over_budget_inputs);
VOXEL_TEST(test_collision_segment_coverage_default_status_is_unavailable);
	VOXEL_TEST(test_block_serializer_stream_peer);
	VOXEL_TEST(test_region_file);
	VOXEL_TEST(test_voxel_stream_region_files);
	VOXEL_TEST(test_voxel_stream_region_files_lods);
#ifdef VOXEL_ENABLE_FAST_NOISE_2
	VOXEL_TEST(test_fast_noise_2_basic);
	VOXEL_TEST(test_fast_noise_2_empty_encoded_node_tree);
#endif
	VOXEL_TEST(test_run_blocky_random_tick);
	VOXEL_TEST(test_flat_map);
	VOXEL_TEST(test_expression_parser);
	VOXEL_TEST(test_voxel_mesher_cubes);
	VOXEL_TEST(test_threaded_task_runner_misc);
	VOXEL_TEST(test_threaded_task_runner_debug_names);
	VOXEL_TEST(test_task_priority_values);
	VOXEL_TEST(test_task_priority_lod_subdivision_order);
	VOXEL_TEST(test_task_priority_lod_distance_beyond_former_clamp);
	VOXEL_TEST(test_task_priority_lod_critical_parent_box);
#ifdef VOXEL_ENABLE_MESH_SDF
	VOXEL_TEST(test_voxel_mesh_sdf_issue463);
#endif
#ifdef VOXEL_ENABLE_MODIFIERS
	VOXEL_TEST(test_modifier_invalidation_box_contains_fractional_aabb);
	VOXEL_TEST(test_modifier_stack_applies_to_fractional_high_face);
	VOXEL_TEST(test_modifier_applies_over_uniform_block);
	VOXEL_TEST(test_modifier_uniform_block_shortcut_kept_without_modifier);
#endif
#ifdef VOXEL_ENABLE_SMOOTH_MESHING
#ifdef VOXEL_ENABLE_GPU
	VOXEL_TEST(test_normalmap_render_gpu);
#endif
#endif
	VOXEL_TEST(test_slot_map);
	VOXEL_TEST(test_box_blur);
	VOXEL_TEST(test_threaded_task_postponing);
	VOXEL_TEST(test_threaded_task_runner_cancelled_postponed_tasks);
	VOXEL_TEST(test_threaded_task_runner_postponed_tasks_follow_priority_cancellation);
	VOXEL_TEST(test_spatial_lock_misc);
	VOXEL_TEST(test_spatial_lock_spam);
	VOXEL_TEST(test_spatial_lock_dependent_map_chunks);
	VOXEL_TEST(test_discord_soakil_copypaste);
#ifdef VOXEL_ENABLE_SQLITE
	VOXEL_TEST(test_voxel_stream_sqlite_key_string_csd_encoding);
	VOXEL_TEST(test_voxel_stream_sqlite_key_blob80_encoding);
	VOXEL_TEST(test_voxel_stream_sqlite_basic);
	VOXEL_TEST(test_voxel_stream_sqlite_coordinate_format);
	VOXEL_TEST(test_voxel_stream_sqlite_transaction_recovery);
#endif
	VOXEL_TEST(test_sdf_hemisphere);
	VOXEL_TEST(test_sdf_buffer_shape_samples_at_cell_centres);
	VOXEL_TEST(test_fnl_range);
	VOXEL_TEST(test_voxel_buffer_set_channel_bytes);
	VOXEL_TEST(test_voxel_buffer_get_channel_bytes);
	VOXEL_TEST(test_voxel_buffer_issue769);
	VOXEL_TEST(test_raycast_sdf);
	VOXEL_TEST(test_raycast_blocky);
	VOXEL_TEST(test_raycast_blocky_no_cache_graph);
	VOXEL_TEST(test_voxel_graph_constant_reduction);
#ifdef VOXEL_ENABLE_SMOOTH_MESHING
	VOXEL_TEST(test_transvoxel_issue772);
#endif
#ifdef VOXEL_ENABLE_INSTANCER
	VOXEL_TEST(test_multimesh_instance_stride);
	VOXEL_TEST(test_multimesh_decode_plain_stride);
	VOXEL_TEST(test_multimesh_decode_skips_color_and_custom_data);
	VOXEL_TEST(test_multimesh_decode_stride_16_sentinel);
	VOXEL_TEST(test_multimesh_decode_empty_input);
	VOXEL_TEST(test_multimesh_decode_clamps_count_to_buffer);
	VOXEL_TEST(test_multimesh_query_applies_block_transform);
	VOXEL_TEST(test_multimesh_query_area_filter);
	VOXEL_TEST(test_instancer_pending_block_in_area);
	VOXEL_TEST(test_instancer_pending_block_in_area_transform);
	VOXEL_TEST(test_instance_generator_material_filter_issue774);
	VOXEL_TEST(test_instance_generator_min_height_noise_default_is_inert);
	VOXEL_TEST(test_instance_generator_min_height_noise_moves_the_limit);
	VOXEL_TEST(test_instance_generator_min_height_noise_is_world_space_across_blocks_and_lod);
	VOXEL_TEST(test_instance_generator_min_height_noise_is_deterministic);
	VOXEL_TEST(test_instance_generator_min_height_noise_with_falloff);
	VOXEL_TEST(test_instance_generator_min_height_noise_properties_round_trip);
	VOXEL_TEST(test_instancer_conversion_duplicates_multimesh);
	VOXEL_TEST(test_instancer_conversion_shares_multimesh);
	VOXEL_TEST(test_instance_generator_max_slope_noise_default_is_inert);
	VOXEL_TEST(test_instance_generator_max_slope_noise_moves_the_limit);
	VOXEL_TEST(test_instance_generator_max_slope_noise_is_world_space_across_blocks_and_lod);
	VOXEL_TEST(test_instance_generator_max_slope_noise_is_deterministic);
	VOXEL_TEST(test_instance_generator_max_slope_noise_with_falloff);
	VOXEL_TEST(test_instance_generator_max_slope_noise_properties_round_trip);
	VOXEL_TEST(test_instancer_exclusion_membership);
	VOXEL_TEST(test_instancer_exclusion_index_cells);
	VOXEL_TEST(test_instancer_exclusion_filter_preserves_order);
	VOXEL_TEST(test_instancer_exclusion_refresh_queue);
	VOXEL_TEST(test_instancer_exclusion_stale_result_rejected);
	VOXEL_TEST(test_instance_generator_geometry_seeding_reproduces_unchanged_triangles);
#ifdef VOXEL_ENABLE_SMOOTH_MESHING
	VOXEL_TEST(test_instance_generator_geometry_seeding_survives_sdf_edit);
#endif
	VOXEL_TEST(test_instance_generator_geometry_seeding_layer_decorrelation);
	VOXEL_TEST(test_instance_generator_geometry_seeding_density);
	VOXEL_TEST(test_instance_generator_geometry_seeding_modes);
	VOXEL_TEST(test_instance_generator_sdf_snap_discard_misses);
	VOXEL_TEST(test_instance_generator_sdf_snap_fallback_picks_nearest_sample);
	VOXEL_TEST(test_instance_generator_sdf_snap_discard_misses_keeps_seeded_instances);
	VOXEL_TEST(test_instance_generator_block_transforms_match_separate_steps);
#endif
	VOXEL_TEST(test_spot_noise);
	VOXEL_TEST(test_voxel_graph_multiple_function_instances);
	VOXEL_TEST(test_voxel_graph_issue783);
	VOXEL_TEST(test_voxel_graph_broad_block);
	VOXEL_TEST(test_voxel_graph_set_default_input_by_name);
	VOXEL_TEST(test_voxel_graph_get_io_indices);
	VOXEL_TEST(test_voxel_graph_xz_caching);
	VOXEL_TEST(test_voxel_graph_powi);
	VOXEL_TEST(test_voxel_graph_sgn_load_script_contract);
	VOXEL_TEST(test_voxel_graph_sgn_clear_script_reverts_ports);
	VOXEL_TEST(test_voxel_graph_sgn_child_resource_change_invalidates_validation);
	VOXEL_TEST(test_voxel_graph_sgn_shader_path_property);
	VOXEL_TEST(test_voxel_graph_sgn_shader_compilation);
	VOXEL_TEST(test_voxel_graph_sgn_shader_project_file_validation);
#ifdef VOXEL_ENABLE_GPU
	VOXEL_TEST(test_voxel_graph_sgn_bad_shader_gpu_generation_fallback);
#endif
	VOXEL_TEST(test_voxel_graph_script_node_contract);
	VOXEL_TEST(test_voxel_graph_script_node_cpu_execution);
	VOXEL_TEST(test_voxel_graph_script_node_debug_compile_does_not_emit_changed);
	VOXEL_TEST(test_voxel_graph_script_node_port_refresh);
	VOXEL_TEST(test_voxel_graph_script_node_copy_keeps_connections_after_reload);
	VOXEL_TEST(test_voxel_graph_script_texture_2d_contract_execution);
	VOXEL_TEST(test_voxel_graph_script_texture_2d_rejects_invalid_bounds);
	VOXEL_TEST(test_voxel_graph_script_texture_2d_clamps_and_rebuilds_snapshot_bounds);
	VOXEL_TEST(test_voxel_graph_script_texture_2d_rejects_missing_contract);
	VOXEL_TEST(test_voxel_graph_script_texture_2d_persistence_keeps_dynamic_connections);
	VOXEL_TEST(test_voxel_graph_script_texture_2d_bounds_enable_broad_block_culling);
#ifdef TOOLS_ENABLED
	VOXEL_TEST(test_voxel_graph_sgn_inspector_hides_validation_properties);
	VOXEL_TEST(test_voxel_graph_editor_create_dynamic_layout_node);
#endif
#ifdef VOXEL_ENABLE_GPU
	VOXEL_TEST(test_voxel_graph_script_texture_2d_gpu_shader_compiles);
#endif
	VOXEL_TEST(test_interval_zero_times_unbounded);
	VOXEL_TEST(test_interval_smooth_union_unbounded);
	VOXEL_TEST(test_voxel_graph_zero_times_unbounded_range);
	VOXEL_TEST(test_voxel_graph_merge_equivalences_matches_pairwise_reference);

	print_line("------------ Voxel tests end -------------");
}

} // namespace zylann::voxel::tests
