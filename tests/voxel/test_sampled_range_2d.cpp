#include "test_sampled_range_2d.h"
#include "../../generators/graph/voxel_generator_graph.h"
#include "../../storage/voxel_buffer.h"
#include "../../util/containers/std_vector.h"
#include "../../util/math/interval.h"
#include "../../util/testing/test_macros.h"
#include <atomic>
#include <cmath>
#include <thread>

namespace zylann::voxel::tests {

using namespace pg;

namespace {

uint32_t add_node(VoxelGraphFunction &f, VoxelGraphFunction::NodeTypeID type) {
	return f.create_node(type, Vector2());
}

uint32_t add_binary(VoxelGraphFunction &f, VoxelGraphFunction::NodeTypeID type, uint32_t a, uint32_t b) {
	const uint32_t n = add_node(f, type);
	f.add_connection(a, 0, n, 0);
	f.add_connection(b, 0, n, 1);
	return n;
}

uint32_t add_scaled(VoxelGraphFunction &f, uint32_t a, float factor) {
	const uint32_t n = add_node(f, VoxelGraphFunction::NODE_MULTIPLY);
	f.add_connection(a, 0, n, 0);
	f.set_node_default_input(n, 1, factor);
	return n;
}

uint32_t add_sin(VoxelGraphFunction &f, uint32_t a) {
	const uint32_t n = add_node(f, VoxelGraphFunction::NODE_SIN);
	f.add_connection(a, 0, n, 0);
	return n;
}

// h(x, z) = 6 sin(0.11 x) sin(0.07 z) + (x - x). The last term is zero, but range analysis takes both x as
// independent, so the ordinary range of h is as wide as the box. With `with_y`, the result is max(y, h).
Ref<VoxelGraphFunction> make_height_function(bool with_y) {
	Ref<VoxelGraphFunction> f;
	f.instantiate();
	const uint32_t n_x = add_node(**f, VoxelGraphFunction::NODE_INPUT_X);
	const uint32_t n_z = add_node(**f, VoxelGraphFunction::NODE_INPUT_Z);
	const uint32_t sx = add_sin(**f, add_scaled(**f, n_x, 0.11f));
	const uint32_t sz = add_sin(**f, add_scaled(**f, n_z, 0.07f));
	const uint32_t waves = add_scaled(**f, add_binary(**f, VoxelGraphFunction::NODE_MULTIPLY, sx, sz), 6.f);
	const uint32_t nothing = add_binary(**f, VoxelGraphFunction::NODE_SUBTRACT, n_x, n_x);
	uint32_t result = add_binary(**f, VoxelGraphFunction::NODE_ADD, waves, nothing);
	if (with_y) {
		const uint32_t n_y = add_node(**f, VoxelGraphFunction::NODE_INPUT_Y);
		result = add_binary(**f, VoxelGraphFunction::NODE_MAX, n_y, result);
	}
	const uint32_t n_out = add_node(**f, VoxelGraphFunction::NODE_OUTPUT_SDF);
	f->add_connection(result, 0, n_out, 0);
	f->auto_pick_inputs_and_outputs();
	return f;
}

float height_at(float x, float z) {
	return 6.f * std::sin(x * 0.11f) * std::sin(z * 0.07f);
}

struct Graph {
	Ref<VoxelGeneratorGraph> generator;
	uint32_t node = 0;
	uint32_t x = 0;
};

// SDF = y - h(x, z), or the value of h alone with `output_height`. h is either the node or the inlined function.
// Without y in the function, the node's y port stays unconnected.
Graph make_graph(Ref<VoxelGraphFunction> func, bool sampled, bool output_height) {
	Graph graph;
	graph.generator.instantiate();
	Ref<VoxelGraphFunction> g = graph.generator->get_main_function();
	const uint32_t n_x = add_node(**g, VoxelGraphFunction::NODE_INPUT_X);
	graph.x = n_x;
	const uint32_t n_z = add_node(**g, VoxelGraphFunction::NODE_INPUT_Z);
	const uint32_t n_y = add_node(**g, VoxelGraphFunction::NODE_INPUT_Y);
	const Span<const VoxelGraphFunction::Port> defs = func->get_input_definitions();
	graph.node = add_node(
			**g, sampled ? VoxelGraphFunction::NODE_SAMPLED_RANGE_2D : VoxelGraphFunction::NODE_FUNCTION
	);
	g->set_node_param(graph.node, 0, func);
	if (sampled) {
		g->add_connection(n_x, 0, graph.node, 0);
		g->add_connection(n_z, 0, graph.node, 1);
		if (defs.size() == 3) {
			g->add_connection(n_y, 0, graph.node, 2);
		}
	} else {
		for (unsigned int i = 0; i < defs.size(); ++i) {
			const uint32_t source = defs[i].type == VoxelGraphFunction::NODE_INPUT_X
					? n_x
					: (defs[i].type == VoxelGraphFunction::NODE_INPUT_Z ? n_z : n_y);
			g->add_connection(source, 0, graph.node, i);
		}
	}
	uint32_t result = graph.node;
	if (!output_height) {
		result = add_binary(**g, VoxelGraphFunction::NODE_SUBTRACT, n_y, graph.node);
	}
	const uint32_t n_out = add_node(**g, VoxelGraphFunction::NODE_OUTPUT_SDF);
	g->add_connection(result, 0, n_out, 0);
	ZN_TEST_ASSERT(graph.generator->compile(true).success);
	return graph;
}

void make_sdf_buffer(VoxelBuffer &buffer, Vector3i size) {
	buffer.create(size.x, size.y, size.z);
	buffer.set_channel_depth(VoxelBuffer::CHANNEL_SDF, VoxelBuffer::DEPTH_32_BIT);
}

void generate(VoxelGeneratorGraph &generator, VoxelBuffer &buffer, Vector3i origin) {
	generator.generate_block(VoxelGenerator::VoxelQueryData{ buffer, origin, 0 });
}

bool sdf_equal(const VoxelBuffer &a, const VoxelBuffer &b) {
	const Vector3i size = a.get_size();
	for (int z = 0; z < size.z; ++z) {
		for (int x = 0; x < size.x; ++x) {
			for (int y = 0; y < size.y; ++y) {
				const float va = a.get_voxel_f(x, y, z, VoxelBuffer::CHANNEL_SDF);
				const float vb = b.get_voxel_f(x, y, z, VoxelBuffer::CHANNEL_SDF);
				if (va != vb) {
					return false;
				}
			}
		}
	}
	return true;
}

} // namespace

// Requirements: WRLD-36
void test_sampled_range_2d_values_equal_the_inlined_function() {
	for (const bool with_y : { false, true }) {
		Ref<VoxelGraphFunction> func = make_height_function(with_y);
		Graph sampled = make_graph(func, true, false);
		Graph inlined = make_graph(func, false, false);
		// Nothing is skipped, so every voxel is computed
		sampled.generator->set_sdf_clip_threshold(1000.f);
		inlined.generator->set_sdf_clip_threshold(1000.f);
		// The last block is above the surface, where max(y, h) does not depend on h
		for (const Vector3i origin :
			 { Vector3i(0, -8, 0), Vector3i(-48, -16, 32), Vector3i(96, 0, -64), Vector3i(0, 40, 0) }) {
			VoxelBuffer a(VoxelBuffer::ALLOCATOR_DEFAULT);
			VoxelBuffer b(VoxelBuffer::ALLOCATOR_DEFAULT);
			make_sdf_buffer(a, Vector3i(16, 16, 16));
			make_sdf_buffer(b, Vector3i(16, 16, 16));
			generate(**sampled.generator, a, origin);
			generate(**inlined.generator, b, origin);
			ZN_TEST_ASSERT(sdf_equal(a, b));
		}
	}
}

// Requirements: WRLD-36
void test_sampled_range_2d_range_is_sampled_values_plus_margin() {
	Ref<VoxelGraphFunction> func = make_height_function(false);
	Graph sampled = make_graph(func, true, true);
	Graph inlined = make_graph(func, false, true);

	const Vector3i min_pos(8, 0, 12);
	const Vector3i max_pos(41, 4, 45);
	float lowest = 1000.f;
	float highest = -1000.f;
	// Box edges included
	for (int iz = 0; iz <= 330; ++iz) {
		for (int ix = 0; ix <= 330; ++ix) {
			const float h = height_at(min_pos.x + ix * 0.1f, min_pos.z + iz * 0.1f);
			lowest = h < lowest ? h : lowest;
			highest = h > highest ? h : highest;
		}
	}

	const math::Interval range = sampled.generator->debug_analyze_range(min_pos, max_pos, false);
	// All values of the box are at least the margin inside the range
	ZN_TEST_ASSERT(range.min <= lowest - 3.9f);
	ZN_TEST_ASSERT(range.max >= highest + 3.9f);
	// And the range is that of the samples, not the ordinary one
	ZN_TEST_ASSERT(range.min >= lowest - 4.1f);
	ZN_TEST_ASSERT(range.max <= highest + 4.1f);
	const math::Interval ordinary = inlined.generator->debug_analyze_range(min_pos, max_pos, false);
	ZN_TEST_ASSERT(ordinary.max - ordinary.min > range.max - range.min + 20.f);
}

// Requirements: WRLD-36
void test_sampled_range_2d_range_covers_both_ends_of_y() {
	Ref<VoxelGraphFunction> func = make_height_function(true);
	Graph sampled = make_graph(func, true, true);
	// h is within [-6, 6] over the box, so max(y, h) spans [h_min at y_min, y_max]
	const math::Interval range = sampled.generator->debug_analyze_range(
			Vector3i(0, -100, 0), Vector3i(32, 50, 32), false
	);
	ZN_TEST_ASSERT(range.min >= -10.1f && range.min <= -3.9f);
	ZN_TEST_ASSERT(std::abs(range.max - 54.f) < 0.01f);
}

// Requirements: WRLD-36
void test_sampled_range_2d_falls_back_to_range_analysis() {
	Ref<VoxelGraphFunction> func = make_height_function(false);
	Graph sampled = make_graph(func, true, true);
	Graph inlined = make_graph(func, false, true);
	// Wider than max_box_size (128)
	const Vector3i min_pos(0, 0, 0);
	const Vector3i max_pos(400, 4, 16);
	const math::Interval range = sampled.generator->debug_analyze_range(min_pos, max_pos, false);
	const math::Interval ordinary = inlined.generator->debug_analyze_range(min_pos, max_pos, false);
	ZN_TEST_ASSERT(range.min == ordinary.min);
	ZN_TEST_ASSERT(range.max == ordinary.max);

	// Non-finite input: x * 1e30 * 1e30 overflows. Ordinary range analysis of h then finds an unbounded range because of
	// x - x, while a sampled range would be bounded.
	Graph overflow = make_graph(func, true, true);
	Ref<VoxelGraphFunction> g = overflow.generator->get_main_function();
	const uint32_t huge = add_scaled(**g, add_scaled(**g, overflow.x, 1e30f), 1e30f);
	g->remove_connection(overflow.x, 0, overflow.node, 0);
	g->add_connection(huge, 0, overflow.node, 0);
	ZN_TEST_ASSERT(overflow.generator->compile(true).success);
	const math::Interval unbounded =
			overflow.generator->debug_analyze_range(Vector3i(1, 0, 1), Vector3i(16, 4, 16), false);
	ZN_TEST_ASSERT(unbounded == math::Interval::from_infinity());
}

// Requirements: WRLD-36
void test_sampled_range_2d_is_thread_safe() {
	Ref<VoxelGraphFunction> func = make_height_function(true);
	Graph sampled = make_graph(func, true, false);
	Graph inlined = make_graph(func, false, false);

	const unsigned int block_count = 24;
	StdVector<Vector3i> origins;
	for (unsigned int i = 0; i < block_count; ++i) {
		origins.push_back(Vector3i(int(i % 5) * 37 - 80, -8 + int(i % 3) * 5, int(i) * 11 - 90));
	}

	std::atomic<uint32_t> failures{ 0 };
	const auto work = [&sampled, &inlined, &origins, &failures](unsigned int first) {
		for (unsigned int i = 0; i < origins.size() * 4; ++i) {
			const Vector3i origin = origins[(first + i * 7) % origins.size()];
			VoxelBuffer a(VoxelBuffer::ALLOCATOR_DEFAULT);
			VoxelBuffer b(VoxelBuffer::ALLOCATOR_DEFAULT);
			make_sdf_buffer(a, Vector3i(16, 16, 16));
			make_sdf_buffer(b, Vector3i(16, 16, 16));
			generate(**sampled.generator, a, origin);
			generate(**inlined.generator, b, origin);
			if (!sdf_equal(a, b)) {
				failures.fetch_add(1);
			}
		}
	};
	StdVector<std::thread> threads;
	for (unsigned int i = 0; i < 8; ++i) {
		threads.push_back(std::thread(work, i));
	}
	for (std::thread &thread : threads) {
		thread.join();
	}
	ZN_TEST_ASSERT(failures.load() == 0);
}

// Requirements: WRLD-36
void test_sampled_range_2d_rejects_empty_blocks_only() {
	Ref<VoxelGraphFunction> func = make_height_function(false);
	Graph sampled = make_graph(func, true, false);
	Graph inlined = make_graph(func, false, false);
	sampled.generator->set_sdf_clip_threshold(1.5f);
	inlined.generator->set_sdf_clip_threshold(1.5f);

	// h is in [-6, 6]: the blocks starting at 20 above and 30 below are empty, the block around 0 has a surface
	const Vector3i origins[3] = { Vector3i(0, 20, 0), Vector3i(0, -30, 0), Vector3i(0, -8, 16) };
	for (unsigned int i = 0; i < 3; ++i) {
		const math::Interval range = sampled.generator->debug_analyze_range(
				origins[i], origins[i] + Vector3i(15, 15, 15), false
		);
		const bool rejected = range.min > 1.5f || range.max < -1.5f;
		ZN_TEST_ASSERT(rejected == (i != 2));
		// Ordinary analysis rejects none of them, which is what the node is for
		const math::Interval ordinary = inlined.generator->debug_analyze_range(
				origins[i], origins[i] + Vector3i(15, 15, 15), false
		);
		ZN_TEST_ASSERT(ordinary.min <= 1.5f && ordinary.max >= -1.5f);

		VoxelBuffer a(VoxelBuffer::ALLOCATOR_DEFAULT);
		make_sdf_buffer(a, Vector3i(16, 16, 16));
		generate(**sampled.generator, a, origins[i]);
		ZN_TEST_ASSERT(a.is_uniform(VoxelBuffer::CHANNEL_SDF) == (i != 2));
		if (i == 2) {
			VoxelBuffer b(VoxelBuffer::ALLOCATOR_DEFAULT);
			make_sdf_buffer(b, Vector3i(16, 16, 16));
			generate(**inlined.generator, b, origins[i]);
			ZN_TEST_ASSERT(sdf_equal(a, b));
		}
	}
}

// Requirements: WRLD-36
void test_sampled_range_2d_rejects_invalid_setup() {
	Ref<VoxelGraphFunction> func = make_height_function(false);
	Graph graph = make_graph(func, true, true);
	Ref<VoxelGraphFunction> g = graph.generator->get_main_function();
	const auto check = [&graph](const char *expected) {
		const CompilationResult result = graph.generator->compile(true);
		ZN_TEST_ASSERT(!result.success);
		ZN_TEST_ASSERT(result.message.find(expected) != -1);
	};

	g->set_node_param(graph.node, 1, 0.f);
	check("sample_spacing");
	g->set_node_param(graph.node, 1, 2.f);
	g->set_node_param(graph.node, 2, -1.f);
	check("margin");
	g->set_node_param(graph.node, 2, 4.f);
	g->set_node_param(graph.node, 3, 100000.f);
	check("max_box_size");
	g->set_node_param(graph.node, 3, 128.f);

	// Only InputX: not a 2D function
	Ref<VoxelGraphFunction> one_input;
	one_input.instantiate();
	const uint32_t o_x = add_node(**one_input, VoxelGraphFunction::NODE_INPUT_X);
	const uint32_t o_out = add_node(**one_input, VoxelGraphFunction::NODE_OUTPUT_SDF);
	one_input->add_connection(o_x, 0, o_out, 0);
	one_input->auto_pick_inputs_and_outputs();
	g->set_node_param(graph.node, 0, one_input);
	check("inputs");

	Ref<VoxelGraphFunction> nested;
	nested.instantiate();
	const uint32_t n_x = add_node(**nested, VoxelGraphFunction::NODE_INPUT_X);
	const uint32_t n_z = add_node(**nested, VoxelGraphFunction::NODE_INPUT_Z);
	const uint32_t n_node = add_node(**nested, VoxelGraphFunction::NODE_SAMPLED_RANGE_2D);
	const uint32_t n_out = add_node(**nested, VoxelGraphFunction::NODE_OUTPUT_SDF);
	nested->set_node_param(n_node, 0, func);
	nested->add_connection(n_x, 0, n_node, 0);
	nested->add_connection(n_z, 0, n_node, 1);
	nested->add_connection(n_node, 0, n_out, 0);
	nested->auto_pick_inputs_and_outputs();
	g->set_node_param(graph.node, 0, nested);
	check("nested");
}

#ifdef VOXEL_ENABLE_GPU

// Requirements: WRLD-36
void test_sampled_range_2d_shader_equals_function_expansion() {
	for (const bool with_y : { false, true }) {
		Ref<VoxelGraphFunction> func = make_height_function(with_y);
		Graph sampled = make_graph(func, true, false);
		Graph inlined = make_graph(func, false, false);
		const VoxelGraphFunction::ShaderResult a = sampled.generator->get_main_function()->get_shader_source();
		const VoxelGraphFunction::ShaderResult b = inlined.generator->get_main_function()->get_shader_source();
		ZN_TEST_ASSERT(a.compilation.success);
		ZN_TEST_ASSERT(b.compilation.success);
		ZN_TEST_ASSERT(a.code_utf8.size() > 0);
		ZN_TEST_ASSERT(a.code_utf8 == b.code_utf8);
	}
}

#endif

} // namespace zylann::voxel::tests
