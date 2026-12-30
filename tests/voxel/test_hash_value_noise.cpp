#include "test_hash_value_noise.h"
#include "../../generators/graph/hash_value_noise.h"
#include "../../generators/graph/voxel_generator_graph.h"
#include "../../util/math/interval.h"
#include "../../util/testing/test_macros.h"
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace zylann::voxel::tests {

using namespace pg;

namespace {

// Integer reference for the lattice hash. Every product is masked to 32 bits, as in the GLSL it mirrors.
float hash_integer_reference(float px, float py) {
	const uint64_t x = uint32_t(int32_t(std::floor(px * 16.f)));
	const uint64_t y = uint32_t(int32_t(std::floor(py * 16.f)));
	uint64_t h = ((x * 0x8da6b343ull) ^ (y * 0xd8163841ull)) & 0xFFFFFFFFull;
	h = ((h ^ (h >> 13)) * 0x5bd1e995ull) & 0xFFFFFFFFull;
	h ^= h >> 15;
	return float(h >> 8) / 16777216.f;
}

// Min and max of the lattice values at corners from floor(min) to floor(max) + 1, per axis
void reference_corner_range(float x0, float x1, float y0, float y1, float &out_min, float &out_max) {
	out_min = 1.f;
	out_max = 0.f;
	for (int64_t i = int64_t(std::floor(x0)); i <= int64_t(std::floor(x1)) + 1; ++i) {
		for (int64_t j = int64_t(std::floor(y0)); j <= int64_t(std::floor(y1)) + 1; ++j) {
			const float v = hash_integer_reference(float(i), float(j));
			out_min = v < out_min ? v : out_min;
			out_max = v > out_max ? v : out_max;
		}
	}
}

// Offsets of the graph inputs, so that samples are not on lattice lines and the derivatives are not zero
const float GRAPH_X_OFFSET = 0.25f;
const float GRAPH_Y_OFFSET = 0.375f;

// Builds X + 0.25 and Y + 0.375 feeding HashValueNoise2D, with the selected output port going to OutputSDF.
Ref<VoxelGeneratorGraph> make_graph(int port, uint32_t &out_noise_node) {
	Ref<VoxelGeneratorGraph> generator;
	generator.instantiate();
	Ref<VoxelGraphFunction> g = generator->get_main_function();
	ZN_ASSERT(g.is_valid());

	const uint32_t n_x = g->create_node(VoxelGraphFunction::NODE_INPUT_X, Vector2());
	const uint32_t n_y = g->create_node(VoxelGraphFunction::NODE_INPUT_Y, Vector2());
	const uint32_t n_x_add = g->create_node(VoxelGraphFunction::NODE_ADD, Vector2());
	const uint32_t n_y_add = g->create_node(VoxelGraphFunction::NODE_ADD, Vector2());
	out_noise_node = g->create_node(VoxelGraphFunction::NODE_HASH_VALUE_NOISE_2D, Vector2());
	const uint32_t n_out = g->create_node(VoxelGraphFunction::NODE_OUTPUT_SDF, Vector2());

	g->set_node_default_input(n_x_add, 1, GRAPH_X_OFFSET);
	g->set_node_default_input(n_y_add, 1, GRAPH_Y_OFFSET);
	g->add_connection(n_x, 0, n_x_add, 0);
	g->add_connection(n_y, 0, n_y_add, 0);
	g->add_connection(n_x_add, 0, out_noise_node, 0);
	g->add_connection(n_y_add, 0, out_noise_node, 1);
	g->add_connection(out_noise_node, port, n_out, 0);
	return generator;
}

} // namespace

// Requirements: WRLD-33
void test_hash_value_noise_lattice_matches_integer_reference() {
	// Negative, zero, large, and 1/16 offset coordinates
	const float points[][2] = {
		{ 0.f, 0.f },
		{ 1.f, 0.f },
		{ 0.f, 1.f },
		{ -1.f, -1.f },
		{ 1000.f, -2000.f },
		{ 123456.f, -654321.f },
		{ 0.0625f, 0.125f },
		{ -0.0625f, 3.9375f },
		{ -2.5f, 7.f },
		{ 0.5f, -0.5f },
	};
	for (const auto &p : points) {
		const float expected = hash_integer_reference(p[0], p[1]);
		const float actual = pg::hash_value_noise_lattice(p[0], p[1]);
		ZN_TEST_ASSERT(actual == expected);
		ZN_TEST_ASSERT(actual >= 0.f && actual < 1.f);
	}
}

// Requirements: WRLD-33
void test_hash_value_noise_derivatives_match_finite_difference() {
	const float e = 1e-3f;
	for (float x = -3.1f; x < 3.1f; x += 0.37f) {
		for (float y = -3.1f; y < 3.1f; y += 0.41f) {
			float value;
			float dx;
			float dy;
			pg::hash_value_noise_2d(x, y, value, dx, dy);
			ZN_TEST_ASSERT(value >= 0.f && value <= 1.f);

			float v_xp;
			float v_xm;
			float v_yp;
			float v_ym;
			float unused_dx;
			float unused_dy;
			pg::hash_value_noise_2d(x + e, y, v_xp, unused_dx, unused_dy);
			pg::hash_value_noise_2d(x - e, y, v_xm, unused_dx, unused_dy);
			pg::hash_value_noise_2d(x, y + e, v_yp, unused_dx, unused_dy);
			pg::hash_value_noise_2d(x, y - e, v_ym, unused_dx, unused_dy);

			ZN_TEST_ASSERT(std::abs(dx - (v_xp - v_xm) / (2.f * e)) < 2e-2f);
			ZN_TEST_ASSERT(std::abs(dy - (v_yp - v_ym) / (2.f * e)) < 2e-2f);
		}
	}
}

// Requirements: WRLD-33
void test_hash_value_noise_corner_range() {
	// Non-degenerate box: the range must equal the min and max of the corner lattice values
	{
		const float x0 = 0.25f;
		const float x1 = 4.5f;
		const float y0 = -2.5f;
		const float y1 = 1.75f;
		float ref_min;
		float ref_max;
		reference_corner_range(x0, x1, y0, y1, ref_min, ref_max);
		ZN_TEST_ASSERT(ref_max - ref_min > 0.f);

		float out_min;
		float out_max;
		float out_deriv_bound;
		pg::hash_value_noise_range(x0, x1, y0, y1, out_min, out_max, out_deriv_bound);
		// The range may be widened by a small rounding tolerance, never narrowed
		ZN_TEST_ASSERT(out_min <= ref_min);
		ZN_TEST_ASSERT(out_max >= ref_max);
		ZN_TEST_ASSERT(ref_min - out_min < 1e-5f);
		ZN_TEST_ASSERT(out_max - ref_max < 1e-5f);
		ZN_TEST_ASSERT(out_max - out_min > 0.f);
		ZN_TEST_ASSERT(std::abs(out_deriv_bound - 1.5f * (ref_max - ref_min)) < 1e-4f);
	}
	// Huge box: falls back to the full range
	{
		float out_min;
		float out_max;
		float out_deriv_bound;
		pg::hash_value_noise_range(-1000.f, 1000.f, -1000.f, 1000.f, out_min, out_max, out_deriv_bound);
		ZN_TEST_ASSERT(out_min == 0.f);
		ZN_TEST_ASSERT(out_max == 1.f);
		ZN_TEST_ASSERT(out_deriv_bound == 1.5f);
	}
	// Coordinates at and beyond 2^24, where float steps of 1 stop advancing: must terminate with the full range
	{
		const float big = 16777216.f; // 2^24
		const float cases[][4] = { { big, big, 0.f, 0.f }, { 0.f, 0.f, big, big }, { big, big + 2.f, big, big },
								   { -big * 2.f, -big * 2.f, 0.f, 1.f } };
		for (const auto &c : cases) {
			float out_min;
			float out_max;
			float out_deriv_bound;
			pg::hash_value_noise_range(c[0], c[1], c[2], c[3], out_min, out_max, out_deriv_bound);
			ZN_TEST_ASSERT(out_min == 0.f);
			ZN_TEST_ASSERT(out_max == 1.f);
			ZN_TEST_ASSERT(out_deriv_bound == 1.5f);
		}
	}
	// Just below 2^24 the corner range is still computed, and it must contain the corner values
	{
		const float x = 16777215.f; // 2^24 - 1, the corners are 2^24 - 1 and 2^24
		float out_min;
		float out_max;
		float out_deriv_bound;
		pg::hash_value_noise_range(x, x, 0.f, 0.f, out_min, out_max, out_deriv_bound);
		const float v0 = hash_integer_reference(x, 0.f);
		const float v1 = hash_integer_reference(x + 1.f, 0.f);
		const float v2 = hash_integer_reference(x, 1.f);
		const float v3 = hash_integer_reference(x + 1.f, 1.f);
		ZN_TEST_ASSERT(out_min <= std::min(std::min(v0, v1), std::min(v2, v3)));
		ZN_TEST_ASSERT(out_max >= std::max(std::max(v0, v1), std::max(v2, v3)));
		ZN_TEST_ASSERT(out_min >= 0.f && out_max <= 1.f);
	}
	// Non-finite bounds: falls back to the full range
	{
		float out_min;
		float out_max;
		float out_deriv_bound;
		pg::hash_value_noise_range(0.f, NAN, 0.f, 1.f, out_min, out_max, out_deriv_bound);
		ZN_TEST_ASSERT(out_min == 0.f);
		ZN_TEST_ASSERT(out_max == 1.f);
	}
}

// Requirements: WRLD-33
void test_hash_value_noise_graph_evaluates_outputs() {
	// Evaluates each output of the compiled graph (through process_buffer_func) against the CPU function
	const Vector3i samples[] = { Vector3i(3, 5, 0), Vector3i(-4, 2, 0), Vector3i(0, 0, 0), Vector3i(-7, -6, 0) };
	for (int port = 0; port < 3; ++port) {
		uint32_t n_noise;
		Ref<VoxelGeneratorGraph> generator = make_graph(port, n_noise);
		CompilationResult result = generator->compile(true);
		ZN_TEST_ASSERT(result.success);

		for (const Vector3i &p : samples) {
			float value;
			float dx;
			float dy;
			pg::hash_value_noise_2d(float(p.x) + GRAPH_X_OFFSET, float(p.y) + GRAPH_Y_OFFSET, value, dx, dy);
			const float expected = port == 0 ? value : (port == 1 ? dx : dy);
			const float actual = generator->generate_single(p, VoxelBuffer::CHANNEL_SDF).f;
			ZN_TEST_ASSERT(std::abs(actual - expected) < 1e-6f);
		}
	}
}

// Requirements: WRLD-33
void test_hash_value_noise_node_range() {
	// Analysed ranges must contain every sampled output, and the value range must not be degenerate
	const float derivative_bound = 1.5f;
	for (int port = 0; port < 3; ++port) {
		uint32_t n_noise;
		Ref<VoxelGeneratorGraph> generator = make_graph(port, n_noise);
		CompilationResult result = generator->compile(true);
		ZN_TEST_ASSERT(result.success);

		generator->debug_analyze_range(Vector3i(-8, -8, 0), Vector3i(8, 8, 1), true);
		uint32_t addr;
		ZN_TEST_ASSERT(generator->try_get_output_port_address(ProgramGraph::PortLocation{ n_noise, uint32_t(port) }, addr));
		const math::Interval range = generator->get_last_state_from_current_thread().get_range(addr);

		if (port == 0) {
			ZN_TEST_ASSERT(range.max - range.min > 0.f);
			ZN_TEST_ASSERT(math::Interval(0.f, 1.f).contains(range));
		} else {
			ZN_TEST_ASSERT(math::Interval(-derivative_bound, derivative_bound).contains(range));
		}

		for (int y = -8; y <= 8; y += 3) {
			for (int x = -8; x <= 8; x += 3) {
				const float v = generator->generate_single(Vector3i(x, y, 0), VoxelBuffer::CHANNEL_SDF).f;
				ZN_TEST_ASSERT(range.contains(v));
			}
		}
	}

	// Huge box: analysis falls back to the full value range
	{
		uint32_t n_noise;
		Ref<VoxelGeneratorGraph> generator = make_graph(0, n_noise);
		CompilationResult result = generator->compile(true);
		ZN_TEST_ASSERT(result.success);
		generator->debug_analyze_range(Vector3i(-1000, -1000, 0), Vector3i(1000, 1000, 1), true);
		uint32_t addr;
		ZN_TEST_ASSERT(generator->try_get_output_port_address(ProgramGraph::PortLocation{ n_noise, 0 }, addr));
		const math::Interval range = generator->get_last_state_from_current_thread().get_range(addr);
		ZN_TEST_ASSERT(range.min == 0.f);
		ZN_TEST_ASSERT(range.max == 1.f);
	}
}

// Requirements: WRLD-33
void test_hash_value_noise_shader_generation() {
#ifdef VOXEL_ENABLE_GPU
	for (int port = 0; port < 3; ++port) {
		uint32_t n_noise;
		Ref<VoxelGeneratorGraph> generator = make_graph(port, n_noise);
		CompilationResult result = generator->compile(true);
		ZN_TEST_ASSERT(result.success);

		VoxelGenerator::ShaderSourceData ssd;
		ZN_TEST_ASSERT(generator->get_shader_source(ssd));
		ZN_TEST_ASSERT(ssd.glsl.find("vg_hash_value_noise_2d") != -1);
	}
#endif
}

// Builds X and Y feeding Hash2D directly, with its output going to OutputSDF.
namespace {
Ref<VoxelGeneratorGraph> make_hash_2d_graph(uint32_t &out_hash_node) {
	Ref<VoxelGeneratorGraph> generator;
	generator.instantiate();
	Ref<VoxelGraphFunction> g = generator->get_main_function();
	ZN_ASSERT(g.is_valid());

	const uint32_t n_x = g->create_node(VoxelGraphFunction::NODE_INPUT_X, Vector2());
	const uint32_t n_y = g->create_node(VoxelGraphFunction::NODE_INPUT_Y, Vector2());
	// Constant offsets make the hash inputs non-integer: X + 0.3125 and Y - 0.0625
	const uint32_t n_x_add = g->create_node(VoxelGraphFunction::NODE_ADD, Vector2());
	const uint32_t n_y_add = g->create_node(VoxelGraphFunction::NODE_ADD, Vector2());
	g->set_node_default_input(n_x_add, 1, 0.3125f);
	g->set_node_default_input(n_y_add, 1, -0.0625f);
	out_hash_node = g->create_node(VoxelGraphFunction::NODE_HASH_2D, Vector2());
	const uint32_t n_out = g->create_node(VoxelGraphFunction::NODE_OUTPUT_SDF, Vector2());

	g->add_connection(n_x, 0, n_x_add, 0);
	g->add_connection(n_y, 0, n_y_add, 0);
	g->add_connection(n_x_add, 0, out_hash_node, 0);
	g->add_connection(n_y_add, 0, out_hash_node, 1);
	g->add_connection(out_hash_node, 0, n_out, 0);
	return generator;
}
} // namespace

// Requirements: WRLD-33
void test_hash_2d_node_matches_reference() {
	uint32_t n_hash;
	Ref<VoxelGeneratorGraph> generator = make_hash_2d_graph(n_hash);
	CompilationResult result = generator->compile(true);
	ZN_TEST_ASSERT(result.success);

	// Non-integer, negative, and large points: the hash quantises to 1/16, so these must match the lattice function
	const Vector3i samples[] = { Vector3i(0, 0, 0), Vector3i(-3, 7, 0), Vector3i(12345, -6789, 0) };
	for (const Vector3i &p : samples) {
		const float expected = pg::hash_value_noise_lattice(float(p.x) + 0.3125f, float(p.y) - 0.0625f);
		const float actual = generator->generate_single(p, VoxelBuffer::CHANNEL_SDF).f;
		ZN_TEST_ASSERT(actual == expected);
	}
}

// Requirements: WRLD-33
void test_hash_2d_node_range() {
	uint32_t n_hash;
	Ref<VoxelGeneratorGraph> generator = make_hash_2d_graph(n_hash);
	CompilationResult result = generator->compile(true);
	ZN_TEST_ASSERT(result.success);

	// Inputs inside one 1/16 cell: the range is the single hash value
	generator->debug_analyze_range(Vector3i(0, 0, 0), Vector3i(0, 0, 1), true);
	uint32_t addr;
	ZN_TEST_ASSERT(generator->try_get_output_port_address(ProgramGraph::PortLocation{ n_hash, 0 }, addr));
	const math::Interval single = generator->get_last_state_from_current_thread().get_range(addr);
	// Inputs are X + 0.3125 and Y - 0.0625, so the single cell is at (0.3125, -0.0625)
	const float expected = pg::hash_value_noise_lattice(0.3125f, -0.0625f);
	ZN_TEST_ASSERT(single.min == expected);
	ZN_TEST_ASSERT(single.max == expected);

	// Inputs spanning several cells: the range is the full output range
	generator->debug_analyze_range(Vector3i(-8, -8, 0), Vector3i(8, 8, 1), true);
	ZN_TEST_ASSERT(generator->try_get_output_port_address(ProgramGraph::PortLocation{ n_hash, 0 }, addr));
	const math::Interval wide = generator->get_last_state_from_current_thread().get_range(addr);
	ZN_TEST_ASSERT(wide.min == 0.f);
	ZN_TEST_ASSERT(wide.max == 1.f);
}

// Requirements: WRLD-33
void test_hash_2d_node_shader_generation() {
#ifdef VOXEL_ENABLE_GPU
	uint32_t n_hash;
	Ref<VoxelGeneratorGraph> generator = make_hash_2d_graph(n_hash);
	CompilationResult result = generator->compile(true);
	ZN_TEST_ASSERT(result.success);

	VoxelGenerator::ShaderSourceData ssd;
	ZN_TEST_ASSERT(generator->get_shader_source(ssd));
	ZN_TEST_ASSERT(ssd.glsl.find("vg_hash_value_noise_lattice") != -1);
#endif
}

} // namespace zylann::voxel::tests
