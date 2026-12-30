#ifndef VOXEL_TEST_VOXEL_GRAPH_H
#define VOXEL_TEST_VOXEL_GRAPH_H

namespace zylann::voxel::tests {

void test_voxel_graph_invalid_connection();
void test_voxel_graph_generator_default_graph_compilation();
void test_voxel_graph_sphere_on_plane();
void test_voxel_graph_clamp_simplification();
void test_voxel_graph_generator_expressions();
void test_voxel_graph_generator_expressions_2();
void test_voxel_graph_generator_texturing();
void test_voxel_graph_equivalence_merging();
void test_voxel_graph_generate_block_with_input_sdf();
void test_voxel_graph_functions_pass_through();
void test_voxel_graph_functions_nested_pass_through();
void test_voxel_graph_functions_autoconnect();
void test_voxel_graph_functions_io_mismatch();
void test_voxel_graph_functions_misc();
#ifdef VOXEL_ENABLE_GPU
void test_voxel_graph_issue461();
#endif
void test_voxel_graph_fuzzing();
#ifdef VOXEL_ENABLE_FAST_NOISE_2
void test_voxel_graph_issue427();
#ifdef TOOLS_ENABLED
void test_voxel_graph_hash();
#endif
#endif
#ifdef VOXEL_ENABLE_GPU
void test_voxel_graph_issue471();
#endif
void test_voxel_graph_unused_single_texture_output();
void test_voxel_graph_spots2d_optimized_execution_map();
void test_voxel_graph_unused_inner_output();
void test_voxel_graph_function_execute();
void test_voxel_graph_image();
void test_voxel_graph_many_weight_outputs();
void test_image_range_grid();
void test_voxel_graph_many_subdivisions();
void test_voxel_graph_non_square_image();
void test_voxel_graph_4_default_weights();
void test_voxel_graph_empty_image();
void test_voxel_graph_constant_reduction();
void test_voxel_graph_multiple_function_instances();
void test_voxel_graph_issue783();
void test_voxel_graph_broad_block();
void test_voxel_graph_set_default_input_by_name();
void test_voxel_graph_get_io_indices();
void test_voxel_graph_xz_caching();
void test_voxel_graph_powi();
void test_voxel_graph_sgn_load_script_contract();
void test_voxel_graph_sgn_clear_script_reverts_ports();
void test_voxel_graph_sgn_child_resource_change_invalidates_validation();
void test_voxel_graph_sgn_shader_path_property();
void test_voxel_graph_sgn_shader_compilation();
void test_voxel_graph_sgn_shader_project_file_validation();
#ifdef VOXEL_ENABLE_GPU
void test_voxel_graph_sgn_bad_shader_gpu_generation_fallback();
#endif
void test_voxel_graph_script_node_contract();
void test_voxel_graph_script_node_cpu_execution();
void test_voxel_graph_script_node_debug_compile_does_not_emit_changed();
void test_voxel_graph_script_node_port_refresh();
void test_voxel_graph_script_node_copy_keeps_connections_after_reload();
void test_voxel_graph_script_texture_2d_contract_execution();
void test_voxel_graph_script_texture_2d_rejects_invalid_bounds();
void test_voxel_graph_script_texture_2d_clamps_and_rebuilds_snapshot_bounds();
void test_voxel_graph_script_texture_2d_rejects_missing_contract();
void test_voxel_graph_script_texture_2d_persistence_keeps_dynamic_connections();
void test_voxel_graph_script_texture_2d_bounds_enable_broad_block_culling();
#ifdef TOOLS_ENABLED
void test_voxel_graph_sgn_inspector_hides_validation_properties();
void test_voxel_graph_editor_create_dynamic_layout_node();
#endif
#ifdef VOXEL_ENABLE_GPU
void test_voxel_graph_script_texture_2d_gpu_shader_compiles();
#endif
void test_interval_zero_times_unbounded();
void test_interval_smooth_union_unbounded();
void test_voxel_graph_zero_times_unbounded_range();
void test_voxel_graph_merge_equivalences_matches_pairwise_reference();

} // namespace zylann::voxel::tests

#endif // VOXEL_TEST_VOXEL_GRAPH_H
