#include "test_hash_value_noise.h"
#include "../../generators/graph/hash_value_noise.h"
#include "../../generators/graph/voxel_generator_graph.h"
#include "../../util/math/interval.h"
#include "../../util/testing/test_macros.h"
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
void test_hash_value_noise_node_range() {
	Ref<VoxelGeneratorGraph> generator;
	generator.instantiate();
	uint32_t n_noise;
	{
		Ref<VoxelGraphFunction> g = generator->get_main_function();
		ZN_ASSERT(g.is_valid());

		// X, Y --- HashValueNoise2D --- value, dx, dy summed into OutputSDF
		const uint32_t n_x = g->create_node(VoxelGraphFunction::NODE_INPUT_X, Vector2());
		const uint32_t n_y = g->create_node(VoxelGraphFunction::NODE_INPUT_Y, Vector2());
		n_noise = g->create_node(VoxelGraphFunction::NODE_HASH_VALUE_NOISE_2D, Vector2());
		const uint32_t n_add0 = g->create_node(VoxelGraphFunction::NODE_ADD, Vector2());
		const uint32_t n_add1 = g->create_node(VoxelGraphFunction::NODE_ADD, Vector2());
		const uint32_t n_out = g->create_node(VoxelGraphFunction::NODE_OUTPUT_SDF, Vector2());

		g->add_connection(n_x, 0, n_noise, 0);
		g->add_connection(n_y, 0, n_noise, 1);
		g->add_connection(n_noise, 0, n_add0, 0);
		g->add_connection(n_noise, 1, n_add0, 1);
		g->add_connection(n_add0, 0, n_add1, 0);
		g->add_connection(n_noise, 2, n_add1, 1);
		g->add_connection(n_add1, 0, n_out, 0);
	}

	CompilationResult result = generator->compile(true);
	ZN_TEST_ASSERT(result.success);

	generator->debug_analyze_range(Vector3i(-40, -40, 0), Vector3i(40, 40, 1), true);
	const pg::Runtime::State &state = generator->get_last_state_from_current_thread();

	uint32_t addr_value;
	uint32_t addr_dx;
	uint32_t addr_dy;
	ZN_TEST_ASSERT(generator->try_get_output_port_address(ProgramGraph::PortLocation{ n_noise, 0 }, addr_value));
	ZN_TEST_ASSERT(generator->try_get_output_port_address(ProgramGraph::PortLocation{ n_noise, 1 }, addr_dx));
	ZN_TEST_ASSERT(generator->try_get_output_port_address(ProgramGraph::PortLocation{ n_noise, 2 }, addr_dy));

	// Lattice values lie in [0, 1); the smoothstep derivatives are bounded by 1.5 times the lattice difference
	ZN_TEST_ASSERT(math::Interval(0.f, 1.f).contains(state.get_range(addr_value)));
	ZN_TEST_ASSERT(math::Interval(-1.5f, 1.5f).contains(state.get_range(addr_dx)));
	ZN_TEST_ASSERT(math::Interval(-1.5f, 1.5f).contains(state.get_range(addr_dy)));
}

} // namespace zylann::voxel::tests
