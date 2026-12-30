#include "test_plane_envelope_node.h"
#include "../../generators/graph/voxel_generator_graph.h"
#include "../../generators/graph/voxel_graph_function.h"
#include "../../util/math/interval.h"
#include "../../util/testing/test_macros.h"
#include "core/config/project_settings.h"
#include "core/io/dir_access.h"
#include "core/io/resource_loader.h"
#include "core/io/resource_saver.h"
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace zylann::voxel::tests {

using namespace pg;

namespace {

// Peaks use a flat layout: cx, cz, then (h0, kx, kz) for each plane of the peak
struct PeakPlane {
	float h0;
	float kx;
	float kz;
};

struct Peak {
	float cx;
	float cz;
	std::vector<PeakPlane> planes;
};

std::vector<float> flatten_peaks(const std::vector<Peak> &peaks) {
	std::vector<float> out;
	for (const Peak &peak : peaks) {
		out.push_back(peak.cx);
		out.push_back(peak.cz);
		for (const PeakPlane &plane : peak.planes) {
			out.push_back(plane.h0);
			out.push_back(plane.kx);
			out.push_back(plane.kz);
		}
	}
	return out;
}

// Literal transcription of the design, section 4
void reference_plane_envelope(const std::vector<Peak> &peaks, float floor, float x, float z, float &out_h, float &out_dx, float &out_dz) {
	float env = floor;
	float ex = 0.f;
	float ez = 0.f;
	for (const Peak &peak : peaks) {
		const float px = x - peak.cx;
		const float pz = z - peak.cz;
		float h = peak.planes[0].h0 + peak.planes[0].kx * px + peak.planes[0].kz * pz;
		float gx = peak.planes[0].kx;
		float gz = peak.planes[0].kz;
		for (size_t j = 1; j < peak.planes.size(); ++j) {
			const PeakPlane &q = peak.planes[j];
			const float v = q.h0 + q.kx * px + q.kz * pz;
			if (v < h) {
				h = v;
				gx = q.kx;
				gz = q.kz;
			}
		}
		if (h > env) {
			env = h;
			ex = gx;
			ez = gz;
		}
	}
	out_h = env;
	out_dx = ex;
	out_dz = ez;
}

const std::vector<Peak> TWO_PEAKS = {
	{ 0.f, 0.f, { { 1.f, 0.5f, 0.f }, { 0.5f, -0.25f, 0.75f } } },
	{ 10.f, -5.f, { { 2.f, 0.f, 1.f }, { 1.5f, 0.3f, -0.2f } } },
};

Ref<VoxelGeneratorGraph> make_plane_graph(
		const std::vector<float> &flat_peaks,
		int planes_per_peak,
		float floor,
		int output_index,
		uint32_t &out_node
) {
	Ref<VoxelGeneratorGraph> generator;
	generator.instantiate();
	Ref<VoxelGraphFunction> g = generator->get_main_function();
	const uint32_t n_x = g->create_node(VoxelGraphFunction::NODE_INPUT_X, Vector2());
	const uint32_t n_z = g->create_node(VoxelGraphFunction::NODE_INPUT_Z, Vector2());
	out_node = g->create_node(VoxelGraphFunction::NODE_PLANE_ENVELOPE_2D, Vector2());
	const uint32_t n_out = g->create_node(VoxelGraphFunction::NODE_OUTPUT_SDF, Vector2());
	g->set_node_param(out_node, 0, planes_per_peak);
	PackedFloat32Array packed;
	for (float v : flat_peaks) {
		packed.push_back(v);
	}
	g->set_node_param(out_node, 1, packed);
	g->set_node_param(out_node, 2, floor);
	g->add_connection(n_x, 0, out_node, 0);
	g->add_connection(n_z, 0, out_node, 1);
	g->add_connection(out_node, output_index, n_out, 0);
	return generator;
}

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

} // namespace

// Requirements: WRLD-36
void test_plane_envelope_two_peaks() {
	const float floor = 0.1f;
	const float points[][2] = { { 0.25f, 0.75f }, { -3.4f, 2.9f }, { 9.5f, -4.2f }, { 12.f, -6.f } };
	for (int output_index = 0; output_index < 3; ++output_index) {
		uint32_t n_node;
		Ref<VoxelGeneratorGraph> generator = make_plane_graph(flatten_peaks(TWO_PEAKS), 2, floor, output_index, n_node);
		ZN_TEST_ASSERT(generator->compile(true).success);
		for (const auto &pt : points) {
			float expected_h;
			float expected_dx;
			float expected_dz;
			reference_plane_envelope(TWO_PEAKS, floor, pt[0], pt[1], expected_h, expected_dx, expected_dz);
			const float expected = output_index == 0 ? expected_h : (output_index == 1 ? expected_dx : expected_dz);
			const float actual = sample_plane(**generator, pt[0], pt[1]);
			ZN_TEST_ASSERT(std::abs(actual - expected) <= 1e-5f * (1.f + std::abs(expected)));
		}
	}
}

// Requirements: WRLD-36
void test_plane_envelope_gradients_hand_computed() {
	// At (1, 0) the winning plane of peak 0 is {0.5, -0.25, 0.75}, with value 0.25 above the floor of 0.1. Peak 1 is
	// lower there (its winning plane gives -2.2), so the result is height 0.25, dx -0.25, dz 0.75.
	const float expected[3] = { 0.25f, -0.25f, 0.75f };
	for (int output_index = 0; output_index < 3; ++output_index) {
		uint32_t n_node;
		Ref<VoxelGeneratorGraph> generator = make_plane_graph(flatten_peaks(TWO_PEAKS), 2, 0.1f, output_index, n_node);
		ZN_TEST_ASSERT(generator->compile(true).success);
		ZN_TEST_ASSERT(std::abs(sample_plane(**generator, 1.f, 0.f) - expected[output_index]) <= 1e-5f);
	}
}

// Requirements: WRLD-36
void test_plane_envelope_plane_tie() {
	// Both planes of the peak equal 1 at (0, 0). The strict < keeps the first plane, so dz is 0.5, not -0.5.
	const std::vector<Peak> peaks = { { 0.f, 0.f, { { 1.f, 0.f, 0.5f }, { 1.f, 0.f, -0.5f } } } };
	const float expected[3] = { 1.f, 0.f, 0.5f };
	for (int output_index = 0; output_index < 3; ++output_index) {
		uint32_t n_node;
		Ref<VoxelGeneratorGraph> generator = make_plane_graph(flatten_peaks(peaks), 2, 0.1f, output_index, n_node);
		ZN_TEST_ASSERT(generator->compile(true).success);
		ZN_TEST_ASSERT(std::abs(sample_plane(**generator, 0.f, 0.f) - expected[output_index]) <= 1e-5f);
	}
}

// Requirements: WRLD-36
void test_plane_envelope_peak_tie() {
	// Both single-plane peaks equal 1 at (0, 0). The strict > keeps the first peak, so dx is 0 and dz is 0.5.
	const std::vector<Peak> peaks = { { 0.f, 0.f, { { 1.f, 0.f, 0.5f } } }, { 0.f, 0.f, { { 1.f, 0.25f, 0.f } } } };
	const float expected[3] = { 1.f, 0.f, 0.5f };
	for (int output_index = 0; output_index < 3; ++output_index) {
		uint32_t n_node;
		Ref<VoxelGeneratorGraph> generator = make_plane_graph(flatten_peaks(peaks), 1, 0.1f, output_index, n_node);
		ZN_TEST_ASSERT(generator->compile(true).success);
		ZN_TEST_ASSERT(std::abs(sample_plane(**generator, 0.f, 0.f) - expected[output_index]) <= 1e-5f);
	}
}

// Requirements: WRLD-36
void test_plane_envelope_empty_gives_floor() {
	uint32_t n_node;
	Ref<VoxelGeneratorGraph> generator = make_plane_graph({}, 3, 0.25f, 0, n_node);
	ZN_TEST_ASSERT(generator->compile(true).success);
	const float points[][2] = { { 0.f, 0.f }, { -17.5f, 22.25f } };
	for (const auto &pt : points) {
		ZN_TEST_ASSERT(sample_plane(**generator, pt[0], pt[1]) == 0.25f);
	}
}

// Requirements: WRLD-36
void test_plane_envelope_batch_independent() {
	uint32_t n_node;
	Ref<VoxelGeneratorGraph> generator = make_plane_graph(flatten_peaks(TWO_PEAKS), 2, 0.1f, 0, n_node);
	ZN_TEST_ASSERT(generator->compile(true).success);
	const int count = 64;
	float xs[count];
	float zs[count];
	float ys[count];
	for (int i = 0; i < count; ++i) {
		xs[i] = float(i) * 0.61f - 15.f;
		zs[i] = float(i * 5 % 31) * 0.9f - 12.f;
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
void test_plane_envelope_range_contains_samples() {
	for (int output_index = 0; output_index < 3; ++output_index) {
		uint32_t n_node;
		Ref<VoxelGeneratorGraph> generator = make_plane_graph(flatten_peaks(TWO_PEAKS), 2, 0.1f, output_index, n_node);
		ZN_TEST_ASSERT(generator->compile(true).success);
		generator->debug_analyze_range(Vector3i(-32, 0, -32), Vector3i(32, 1, 32), true);
		uint32_t addr;
		ZN_TEST_ASSERT(generator->try_get_output_port_address(ProgramGraph::PortLocation{ n_node, uint32_t(output_index) }, addr));
		const math::Interval range = generator->get_last_state_from_current_thread().get_range(addr);
		// The node's own output is the reference here, so the range is checked against what the graph produces
		for (int z = -32; z <= 32; z += 4) {
			for (int x = -32; x <= 32; x += 4) {
				const float v = sample_plane(**generator, float(x) + 0.5f, float(z) + 0.25f);
				ZN_TEST_ASSERT(v >= range.min && v <= range.max);
			}
		}
	}
}

// Requirements: WRLD-36
void test_plane_envelope_rejects_invalid_params() {
	{
		// Plane values that do not fill whole peaks: 2 planes need stride 8, not 7
		std::vector<float> flat = flatten_peaks(TWO_PEAKS);
		flat.pop_back();
		uint32_t n_node;
		Ref<VoxelGeneratorGraph> generator = make_plane_graph(flat, 2, 0.f, 0, n_node);
		ZN_TEST_ASSERT(!generator->compile(true).success);
	}
	{
		std::vector<float> flat = flatten_peaks(TWO_PEAKS);
		flat[3] = std::nanf("");
		uint32_t n_node;
		Ref<VoxelGeneratorGraph> generator = make_plane_graph(flat, 2, 0.f, 0, n_node);
		ZN_TEST_ASSERT(!generator->compile(true).success);
	}
	{
		// Non-finite floor is rejected (decision (a) on #1952)
		uint32_t n_node;
		Ref<VoxelGeneratorGraph> generator = make_plane_graph(flatten_peaks(TWO_PEAKS), 2, std::nanf(""), 0, n_node);
		ZN_TEST_ASSERT(!generator->compile(true).success);
	}
	{
		uint32_t n_node;
		Ref<VoxelGeneratorGraph> generator = make_plane_graph(flatten_peaks(TWO_PEAKS), 0, 0.f, 0, n_node);
		ZN_TEST_ASSERT(!generator->compile(true).success);
	}
	{
		// Plane counts above the 16-plane limit
		uint32_t n_node;
		Ref<VoxelGeneratorGraph> generator = make_plane_graph({}, 17, 0.f, 0, n_node);
		ZN_TEST_ASSERT(!generator->compile(true).success);
	}
	{
		// Peak counts above the 256-peak limit: 257 single-plane peaks, each stride 5 for 1 plane
		std::vector<float> flat;
		for (int i = 0; i < 257; ++i) {
			flat.insert(flat.end(), { 0.f, 0.f, 0.f, 0.f, 0.f });
		}
		uint32_t n_node;
		Ref<VoxelGeneratorGraph> generator = make_plane_graph(flat, 1, 0.f, 0, n_node);
		ZN_TEST_ASSERT(!generator->compile(true).success);
	}
}

// Requirements: WRLD-36
void test_plane_envelope_shader_rejects_zero_planes() {
	// planes_per_peak 0 with non-empty peaks would index past the plane data in the shader path. Compilation refuses it.
	uint32_t n_node;
	Ref<VoxelGeneratorGraph> generator = make_plane_graph(flatten_peaks(TWO_PEAKS), 0, 0.1f, 0, n_node);
	ZN_TEST_ASSERT(!generator->compile(true).success);
#ifdef VOXEL_ENABLE_GPU
	// Shader generation does not gate on compile(), so this exercises the shader-path guard directly
	const VoxelGraphFunction::ShaderResult shader_res = generator->get_main_function()->get_shader_source();
	ZN_TEST_ASSERT(!shader_res.compilation.success);
	ZN_TEST_ASSERT(shader_res.compilation.message.find("PlaneEnvelope2D") != -1);
#endif
}

// Requirements: WRLD-36
void test_plane_envelope_save_load() {
	// Save the graph function resource to disk, reload it without the resource cache, and check that the peaks and the
	// output survive the round trip.
	uint32_t n_node;
	Ref<VoxelGeneratorGraph> original = make_plane_graph(flatten_peaks(TWO_PEAKS), 2, 0.1f, 0, n_node);
	ZN_TEST_ASSERT(original->compile(true).success);
	Ref<VoxelGraphFunction> function = original->get_main_function();

	const String path = "user://test_plane_envelope_save_load.tres";
	ZN_TEST_ASSERT(ResourceSaver::save(function, path) == OK);
	Ref<VoxelGraphFunction> loaded = ResourceLoader::load(path, "", ResourceFormatLoader::CACHE_MODE_IGNORE);
	DirAccess::remove_absolute(ProjectSettings::get_singleton()->globalize_path(path));
	ZN_TEST_ASSERT(loaded.is_valid());

	const std::vector<float> expected_peaks = flatten_peaks(TWO_PEAKS);
	const PackedFloat32Array loaded_peaks = loaded->get_node_param(n_node, 1);
	ZN_TEST_ASSERT(loaded_peaks.size() == int(expected_peaks.size()));
	std::vector<float> reloaded_values;
	for (int i = 0; i < loaded_peaks.size(); ++i) {
		ZN_TEST_ASSERT(loaded_peaks[i] == expected_peaks[size_t(i)]);
		reloaded_values.push_back(loaded_peaks[i]);
	}
	ZN_TEST_ASSERT(int(loaded->get_node_param(n_node, 0)) == 2);
	ZN_TEST_ASSERT(float(loaded->get_node_param(n_node, 2)) == 0.1f);

	// The generator cannot take a reloaded function, so the output is compared with a graph built from the reloaded values
	uint32_t n_node2;
	Ref<VoxelGeneratorGraph> reloaded = make_plane_graph(reloaded_values, 2, 0.1f, 0, n_node2);
	ZN_TEST_ASSERT(reloaded->compile(true).success);
	const float points[][2] = { { 0.25f, 0.75f }, { 9.5f, -4.2f } };
	for (const auto &pt : points) {
		ZN_TEST_ASSERT(sample_plane(**original, pt[0], pt[1]) == sample_plane(**reloaded, pt[0], pt[1]));
	}
}

// Requirements: WRLD-36
void test_plane_envelope_shader() {
#ifdef VOXEL_ENABLE_GPU
	uint32_t n_node;
	Ref<VoxelGeneratorGraph> generator = make_plane_graph(flatten_peaks(TWO_PEAKS), 2, 2500.1235f, 0, n_node);
	ZN_TEST_ASSERT(generator->compile(true).success);
	VoxelGenerator::ShaderSourceData ssd;
	ZN_TEST_ASSERT(generator->get_shader_source(ssd));
	// Full precision of the floor parameter survives in the generated source
	ZN_TEST_ASSERT(ssd.glsl.find("2.50012354e+03") != std::string::npos);
#endif
}

} // namespace zylann::voxel::tests
