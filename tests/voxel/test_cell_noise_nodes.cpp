#include "test_cell_noise_nodes.h"
#include "../../generators/graph/hash_value_noise.h"
#include "../../generators/graph/voxel_graph_function.h"
#include "../../generators/graph/voxel_generator_graph.h"
#include "../../util/math/interval.h"
#include "../../util/testing/test_macros.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

namespace zylann::voxel::tests {

using namespace pg;

namespace {

// Parameters in the order of the SlopeCellNoise2D node
struct SlopeParams {
	int octaves;
	float frequency;
	float gain;
	float lacunarity;
	float offset_x;
	float offset_z;
	float amplitude;
	float direction_exponent;
	float direction_floor;
	float slope_feedback;
	float jitter;
	float salt_x;
	float salt_y;
};

// Presets from the slice design: ir_detail and ir_rills
const SlopeParams DETAIL_PRESET = { 2, 1.f, 0.5f, 2.f, 0.f, 0.f, 1.f, 0.f, 0.04f, 0.f, 0.8f, 17.2f, 9.1f };
const SlopeParams RILLS_PRESET = { 4, 1.f / 28.f, 0.52f, 2.f, 3.1f, -2.4f, 4.f, -0.2f, 0.04f, 1.f, 0.8f, 17.2f, 9.1f };

// Literal transcription of the design, section 2
float reference_slope_cell_noise(
		const SlopeParams &p,
		float x,
		float z,
		float slope_x,
		float slope_z,
		float strength
) {
	float height = 0.f;
	float amp = p.amplitude * strength;
	float freq = p.frequency;
	float sx = slope_x;
	float sz = slope_z;
	for (int i = 0; i < p.octaves; ++i) {
		const float k = std::pow(std::max(sx * sx + sz * sz, p.direction_floor), p.direction_exponent);
		const float dirx = sx * k;
		const float dirz = sz * k;
		const float sidex = -dirz * 6.2831853f;
		const float sidez = dirx * 6.2831853f;
		const float qx = x * freq + p.offset_x;
		const float qz = z * freq + p.offset_z;
		if (!(std::abs(qx) < 1e7f && std::abs(qz) < 1e7f)) {
			break;
		}
		const float cx = std::floor(qx);
		const float cz = std::floor(qz);
		const float fx = qx - cx;
		const float fz = qz - cz;
		float sum = 0.f;
		float gx = 0.f;
		float gz = 0.f;
		float weights = 0.f;
		for (int a = -1; a <= 1; ++a) {
			for (int b = -1; b <= 1; ++b) {
				const float hx = cx + float(a);
				const float hz = cz + float(b);
				const float rx = (fx - float(a)) - pg::hash_value_noise_lattice(hx, hz) * p.jitter;
				const float rz = (fz - float(b)) - pg::hash_value_noise_lattice(hx + p.salt_x, hz + p.salt_y) * p.jitter;
				const float w = std::max(0.f, std::exp(-(rx * rx + rz * rz) * 2.f) - 0.01111f);
				const float phase = rx * sidex + rz * sidez;
				sum += std::cos(phase) * w;
				gx += -std::sin(phase) * sidex * w;
				gz += -std::sin(phase) * sidez * w;
				weights += w;
			}
		}
		const float d = std::max(weights, 0.001f);
		height += (sum / d) * amp;
		sx += (gx / d) * amp * freq * p.slope_feedback;
		sz += (gz / d) * amp * freq * p.slope_feedback;
		amp *= p.gain;
		freq *= p.lacunarity;
	}
	return height;
}

Ref<VoxelGeneratorGraph> make_slope_graph(
		const SlopeParams &p,
		float slope_x,
		float slope_z,
		float strength,
		uint32_t &out_node
) {
	Ref<VoxelGeneratorGraph> generator;
	generator.instantiate();
	Ref<VoxelGraphFunction> g = generator->get_main_function();
	const uint32_t n_x = g->create_node(VoxelGraphFunction::NODE_INPUT_X, Vector2());
	const uint32_t n_z = g->create_node(VoxelGraphFunction::NODE_INPUT_Z, Vector2());
	out_node = g->create_node(VoxelGraphFunction::NODE_SLOPE_CELL_NOISE_2D, Vector2());
	const uint32_t n_out = g->create_node(VoxelGraphFunction::NODE_OUTPUT_SDF, Vector2());
	g->set_node_default_input(out_node, 2, slope_x);
	g->set_node_default_input(out_node, 3, slope_z);
	g->set_node_default_input(out_node, 4, strength);
	g->set_node_param(out_node, 0, p.octaves);
	g->set_node_param(out_node, 1, p.frequency);
	g->set_node_param(out_node, 2, p.gain);
	g->set_node_param(out_node, 3, p.lacunarity);
	g->set_node_param(out_node, 4, p.offset_x);
	g->set_node_param(out_node, 5, p.offset_z);
	g->set_node_param(out_node, 6, p.amplitude);
	g->set_node_param(out_node, 7, p.direction_exponent);
	g->set_node_param(out_node, 8, p.direction_floor);
	g->set_node_param(out_node, 9, p.slope_feedback);
	g->set_node_param(out_node, 10, p.jitter);
	g->set_node_param(out_node, 11, p.salt_x);
	g->set_node_param(out_node, 12, p.salt_y);
	g->add_connection(n_x, 0, out_node, 0);
	g->add_connection(n_z, 0, out_node, 1);
	g->add_connection(out_node, 0, n_out, 0);
	return generator;
}

// Evaluates a compiled graph whose SDF output is at (x, z) on the plane y = 0
float sample_plane(VoxelGeneratorGraph &generator, float x, float z) {
	const float xs[1] = { x };
	const float ys[1] = { 0.f };
	const float zs[1] = { z };
	float out[1] = { 0.f };
	generator.generate_series(
			Span<const float>(xs, 1),
			Span<const float>(ys, 1),
			Span<const float>(zs, 1),
			VoxelBuffer::CHANNEL_SDF,
			Span<float>(out, 1),
			Vector3f(-64.f, -1.f, -64.f),
			Vector3f(64.f, 1.f, 64.f)
	);
	return out[0];
}

void check_compile_error(VoxelGeneratorGraph &generator, uint32_t node_id, const char *expected_message) {
	const CompilationResult result = generator.compile(true);
	ZN_TEST_ASSERT(!result.success);
	ZN_TEST_ASSERT(result.node_id == int(node_id));
	ZN_TEST_ASSERT(result.message.find(expected_message) != -1);
}

// Graph with X and Z inputs feeding HashCellular2D, whose output `output_index` goes to the SDF output
Ref<VoxelGeneratorGraph> make_hash_cellular_graph(
		float jitter,
		float margin,
		int output_index,
		uint32_t &out_node
) {
	Ref<VoxelGeneratorGraph> generator;
	generator.instantiate();
	Ref<VoxelGraphFunction> g = generator->get_main_function();
	const uint32_t n_x = g->create_node(VoxelGraphFunction::NODE_INPUT_X, Vector2());
	const uint32_t n_z = g->create_node(VoxelGraphFunction::NODE_INPUT_Z, Vector2());
	out_node = g->create_node(VoxelGraphFunction::NODE_HASH_CELLULAR_2D, Vector2());
	const uint32_t n_out = g->create_node(VoxelGraphFunction::NODE_OUTPUT_SDF, Vector2());
	g->set_node_param(out_node, 0, jitter);
	g->set_node_param(out_node, 1, margin);
	g->set_node_param(out_node, 2, 19.2f);
	g->set_node_param(out_node, 3, 7.3f);
	g->add_connection(n_x, 0, out_node, 0);
	g->add_connection(n_z, 0, out_node, 1);
	g->add_connection(out_node, output_index, n_out, 0);
	return generator;
}

// Reference for HashCellular2D, literal transcription of the design, section 3
void reference_hash_cellular(
		float x,
		float y,
		float jitter,
		float margin,
		float salt_x,
		float salt_y,
		float &out_f1,
		float &out_f2
) {
	if (!(std::abs(x) < 1e7f && std::abs(y) < 1e7f)) {
		out_f1 = 0.f;
		out_f2 = 0.f;
		return;
	}
	const float cx = std::floor(x);
	const float cy = std::floor(y);
	const float fx = x - cx;
	const float fy = y - cy;
	float f1 = 10.f;
	float f2 = 10.f;
	for (int a = -1; a <= 1; ++a) {
		for (int b = -1; b <= 1; ++b) {
			const float hx = cx + float(a);
			const float hy = cy + float(b);
			const float dx = ((float(a) + margin) + jitter * pg::hash_value_noise_lattice(hx, hy)) - fx;
			const float dy = ((float(b) + margin) + jitter * pg::hash_value_noise_lattice(hx + salt_x, hy + salt_y)) - fy;
			const float v = dx * dx + dy * dy;
			if (v < f1) {
				f2 = f1;
				f1 = v;
			} else if (v < f2) {
				f2 = v;
			}
		}
	}
	out_f1 = f1;
	out_f2 = f2;
}

} // namespace

// Requirements: WRLD-36
void test_slope_cell_noise_zero_slope() {
	// With zero slope and zero feedback every octave has cos(0) = 1 weighted by itself, so the sum is the geometric
	// series of gains times amplitude and strength
	SlopeParams p = DETAIL_PRESET;
	p.direction_floor = 0.04f;
	p.slope_feedback = 0.f;
	p.amplitude = 1.5f;
	uint32_t n_node;
	Ref<VoxelGeneratorGraph> generator = make_slope_graph(p, 0.f, 0.f, 2.f, n_node);
	ZN_TEST_ASSERT(generator->compile(true).success);

	float series = 0.f;
	float g = 1.f;
	for (int i = 0; i < p.octaves; ++i) {
		series += g;
		g *= p.gain;
	}
	const float expected_height = p.amplitude * 2.f * series;
	const float samples[][2] = { { 0.f, 0.f }, { 3.7f, -1.2f }, { -20.5f, 44.25f } };
	for (const auto &s : samples) {
		ZN_TEST_ASSERT(std::abs(sample_plane(**generator, s[0], s[1]) - expected_height) <= 1e-5f * (1.f + expected_height));
	}
}

// Requirements: WRLD-36
void test_slope_cell_noise_matches_reference() {
	const SlopeParams presets[] = { DETAIL_PRESET, RILLS_PRESET };
	const float slopes[][3] = { { 0.3f, -0.2f, 1.f }, { -0.05f, 0.4f, 0.5f } };
	const float points[][2] = { { 0.25f, 0.75f }, { -13.4f, 7.9f }, { 1234.5f, -6789.1f } };
	for (const SlopeParams &p : presets) {
		for (const auto &s : slopes) {
			uint32_t n_node;
			Ref<VoxelGeneratorGraph> generator = make_slope_graph(p, s[0], s[1], s[2], n_node);
			ZN_TEST_ASSERT(generator->compile(true).success);
			for (const auto &pt : points) {
				const float expected = reference_slope_cell_noise(p, pt[0], pt[1], s[0], s[1], s[2]);
				const float actual = sample_plane(**generator, pt[0], pt[1]);
				ZN_TEST_ASSERT(std::abs(actual - expected) <= 1e-5f * (1.f + std::abs(expected)));
			}
		}
	}
}

// Requirements: WRLD-36
void test_slope_cell_noise_batch_independent() {
	uint32_t n_node;
	Ref<VoxelGeneratorGraph> generator = make_slope_graph(RILLS_PRESET, 0.3f, -0.2f, 1.f, n_node);
	ZN_TEST_ASSERT(generator->compile(true).success);

	const int count = 64;
	float xs[count];
	float zs[count];
	float ys[count];
	for (int i = 0; i < count; ++i) {
		xs[i] = float(i) * 0.71f - 20.f;
		zs[i] = float(i * i % 37) * 1.3f - 11.f;
		ys[i] = 0.f;
	}
	float batched[count];
	generator->generate_series(
			Span<const float>(xs, count),
			Span<const float>(ys, count),
			Span<const float>(zs, count),
			VoxelBuffer::CHANNEL_SDF,
			Span<float>(batched, count),
			Vector3f(-64.f, -1.f, -64.f),
			Vector3f(64.f, 1.f, 64.f)
	);
	for (int i = 0; i < count; ++i) {
		const float single = sample_plane(**generator, xs[i], zs[i]);
		ZN_TEST_ASSERT(single == batched[i]);
	}
}

// Requirements: WRLD-36
void test_slope_cell_noise_range_contains_samples() {
	uint32_t n_node;
	Ref<VoxelGeneratorGraph> generator = make_slope_graph(RILLS_PRESET, 0.3f, -0.2f, 1.f, n_node);
	ZN_TEST_ASSERT(generator->compile(true).success);

	generator->debug_analyze_range(Vector3i(-32, 0, -32), Vector3i(32, 1, 32), true);
	uint32_t addr;
	ZN_TEST_ASSERT(generator->try_get_output_port_address(ProgramGraph::PortLocation{ n_node, 0 }, addr));
	const math::Interval range = generator->get_last_state_from_current_thread().get_range(addr);
	for (int z = -32; z <= 32; z += 4) {
		for (int x = -32; x <= 32; x += 4) {
			const float v = sample_plane(**generator, float(x) + 0.5f, float(z) + 0.25f);
			ZN_TEST_ASSERT(v >= range.min && v <= range.max);
		}
	}
}

// Requirements: WRLD-36
void test_slope_cell_noise_rejects_invalid_params() {
	struct Bad {
		SlopeParams p;
		float slope_x;
	};
	SlopeParams base = DETAIL_PRESET;
	const Bad cases[] = {
		{ [&] {
			SlopeParams p = base;
			p.octaves = 0;
			return p;
		}(),
				0.f },
		{ [&] {
			SlopeParams p = base;
			p.octaves = 9;
			return p;
		}(),
				0.f },
		{ [&] {
			SlopeParams p = base;
			p.frequency = 0.f;
			return p;
		}(),
				0.f },
		{ [&] {
			SlopeParams p = base;
			p.direction_exponent = -0.2f;
			p.direction_floor = 0.f;
			return p;
		}(),
				0.f },
		{ [&] {
			SlopeParams p = base;
			p.direction_exponent = 0.f;
			p.direction_floor = 0.f;
			return p;
		}(),
				0.f },
		{ [&] {
			SlopeParams p = base;
			p.jitter = 1.5f;
			return p;
		}(),
				0.f },
		{ [&] {
			SlopeParams p = base;
			p.gain = std::nanf("");
			return p;
		}(),
				0.f },
	};
	for (const Bad &c : cases) {
		uint32_t n_node;
		Ref<VoxelGeneratorGraph> generator = make_slope_graph(c.p, c.slope_x, 0.f, 1.f, n_node);
		check_compile_error(**generator, n_node, "SlopeCellNoise2D");
	}
}

// Requirements: WRLD-36
void test_slope_cell_noise_shader() {
#ifdef VOXEL_ENABLE_GPU
	uint32_t n_node;
	Ref<VoxelGeneratorGraph> generator = make_slope_graph(RILLS_PRESET, 0.3f, -0.2f, 1.f, n_node);
	ZN_TEST_ASSERT(generator->compile(true).success);
	VoxelGenerator::ShaderSourceData ssd;
	ZN_TEST_ASSERT(generator->get_shader_source(ssd));
	// The lattice hash is defined once, even though the node uses it several times
	const char *definition = "float vg_hash_value_noise_lattice(";
	const size_t first = ssd.glsl.find(definition);
	ZN_TEST_ASSERT(first != std::string::npos);
	ZN_TEST_ASSERT(ssd.glsl.find(definition, first + 1) == std::string::npos);
#endif
}

// Requirements: WRLD-36
void test_hash_cellular_zero_jitter() {
	// Zero jitter puts the points on a regular grid at (i + margin, j + margin)
	const float margin = 0.15f;
	uint32_t n_node;
	Ref<VoxelGeneratorGraph> g1 = make_hash_cellular_graph(0.f, margin, 0, n_node);
	ZN_TEST_ASSERT(g1->compile(true).success);
	uint32_t n_node2;
	Ref<VoxelGeneratorGraph> g2 = make_hash_cellular_graph(0.f, margin, 1, n_node2);
	ZN_TEST_ASSERT(g2->compile(true).success);

	const float points[][2] = { { 0.3f, 0.6f }, { -2.2f, 3.7f }, { 5.45f, -1.8f } };
	for (const auto &pt : points) {
		// Brute force over the grid: nearest and second nearest squared distances
		float d1 = 1e9f;
		float d2 = 1e9f;
		for (int j = -6; j <= 6; ++j) {
			for (int i = -6; i <= 6; ++i) {
				const float dx = float(i) + margin - pt[0];
				const float dy = float(j) + margin - pt[1];
				const float v = dx * dx + dy * dy;
				if (v < d1) {
					d2 = d1;
					d1 = v;
				} else if (v < d2) {
					d2 = v;
				}
			}
		}
		ZN_TEST_ASSERT(std::abs(sample_plane(**g1, pt[0], pt[1]) - d1) <= 1e-5f);
		ZN_TEST_ASSERT(std::abs(sample_plane(**g2, pt[0], pt[1]) - d2) <= 1e-5f);
	}
}

// Requirements: WRLD-36
void test_hash_cellular_matches_reference() {
	const float jitters[] = { 0.7f, 0.25f };
	const float margins[] = { 0.15f, 0.05f };
	const float points[][2] = { { 0.25f, 0.75f }, { -13.4f, 7.9f }, { 1234.5f, -6789.1f } };
	for (float jitter : jitters) {
		for (float margin : margins) {
			uint32_t n_f1;
			uint32_t n_f2;
			Ref<VoxelGeneratorGraph> g1 = make_hash_cellular_graph(jitter, margin, 0, n_f1);
			Ref<VoxelGeneratorGraph> g2 = make_hash_cellular_graph(jitter, margin, 1, n_f2);
			ZN_TEST_ASSERT(g1->compile(true).success);
			ZN_TEST_ASSERT(g2->compile(true).success);
			for (const auto &pt : points) {
				float e1;
				float e2;
				reference_hash_cellular(pt[0], pt[1], jitter, margin, 19.2f, 7.3f, e1, e2);
				ZN_TEST_ASSERT(std::abs(sample_plane(**g1, pt[0], pt[1]) - e1) <= 1e-5f * (1.f + e1));
				ZN_TEST_ASSERT(std::abs(sample_plane(**g2, pt[0], pt[1]) - e2) <= 1e-5f * (1.f + e2));
			}
		}
	}
}

// Requirements: WRLD-36
void test_hash_cellular_batch_independent() {
	uint32_t n_node;
	Ref<VoxelGeneratorGraph> generator = make_hash_cellular_graph(0.7f, 0.15f, 1, n_node);
	ZN_TEST_ASSERT(generator->compile(true).success);

	const int count = 64;
	float xs[count];
	float zs[count];
	float ys[count];
	for (int i = 0; i < count; ++i) {
		xs[i] = float(i) * 0.37f - 12.f;
		zs[i] = float(i * 7 % 29) * 0.83f - 9.f;
		ys[i] = 0.f;
	}
	float batched[count];
	generator->generate_series(
			Span<const float>(xs, count),
			Span<const float>(ys, count),
			Span<const float>(zs, count),
			VoxelBuffer::CHANNEL_SDF,
			Span<float>(batched, count),
			Vector3f(-64.f, -1.f, -64.f),
			Vector3f(64.f, 1.f, 64.f)
	);
	for (int i = 0; i < count; ++i) {
		ZN_TEST_ASSERT(sample_plane(**generator, xs[i], zs[i]) == batched[i]);
	}
}

// Requirements: WRLD-36
void test_hash_cellular_range_contains_samples() {
	for (int output_index = 0; output_index < 2; ++output_index) {
		uint32_t n_node;
		Ref<VoxelGeneratorGraph> generator = make_hash_cellular_graph(0.7f, 0.15f, output_index, n_node);
		ZN_TEST_ASSERT(generator->compile(true).success);

		generator->debug_analyze_range(Vector3i(-32, 0, -32), Vector3i(32, 1, 32), true);
		uint32_t addr;
		ZN_TEST_ASSERT(generator->try_get_output_port_address(ProgramGraph::PortLocation{ n_node, uint32_t(output_index) }, addr));
		const math::Interval range = generator->get_last_state_from_current_thread().get_range(addr);
		// f1 is in [0, 2e^2] and f2 in [0, (1 + margin + jitter)^2 + e^2], with e = max(margin + jitter, 1 - margin)
		const float e = std::max(0.15f + 0.7f, 1.f - 0.15f);
		const float upper = output_index == 0 ? 2.f * e * e : (1.f + 0.15f + 0.7f) * (1.f + 0.15f + 0.7f) + e * e;
		ZN_TEST_ASSERT(range.min <= 0.f + 1e-6f);
		ZN_TEST_ASSERT(range.max >= upper - 1e-3f);

		for (int z = -32; z <= 32; z += 4) {
			for (int x = -32; x <= 32; x += 4) {
				const float v = sample_plane(**generator, float(x) + 0.5f, float(z) + 0.25f);
				ZN_TEST_ASSERT(v >= range.min && v <= range.max);
			}
		}
	}
}

// Requirements: WRLD-36
void test_hash_cellular_rejects_invalid_params() {
	const float cases[][2] = { { 0.7f, -0.1f }, { -0.1f, 0.15f }, { 0.6f, 0.6f }, { std::nanf(""), 0.15f } };
	for (const auto &c : cases) {
		uint32_t n_node;
		Ref<VoxelGeneratorGraph> generator = make_hash_cellular_graph(c[0], c[1], 0, n_node);
		check_compile_error(**generator, n_node, "HashCellular2D");
	}
}

// Requirements: WRLD-36
void test_hash_cellular_shader() {
#ifdef VOXEL_ENABLE_GPU
	uint32_t n_node;
	Ref<VoxelGeneratorGraph> generator = make_hash_cellular_graph(0.7f, 0.15f, 0, n_node);
	ZN_TEST_ASSERT(generator->compile(true).success);
	VoxelGenerator::ShaderSourceData ssd;
	ZN_TEST_ASSERT(generator->get_shader_source(ssd));
#endif
}

} // namespace zylann::voxel::tests
