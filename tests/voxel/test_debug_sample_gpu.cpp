#include "test_debug_sample_gpu.h"
#include "../../generators/graph/voxel_generator_graph.h"
#include "../../generators/graph/voxel_graph_function.h"
#include "../../storage/voxel_buffer.h"
#include "../../util/godot/classes/curve.h"
#include "../../util/godot/classes/rendering_server.h"
#include "../../util/testing/test_macros.h"
#include <cmath>
#include <vector>

namespace zylann::voxel::tests {

using namespace pg;

namespace {

bool has_rendering_device() {
	RenderingServer *rs = RenderingServer::get_singleton();
	return rs != nullptr && rs->get_rendering_device() != nullptr;
}

// SDF = Y, or SDF = Curve(Y) when a curve is given
Ref<VoxelGeneratorGraph> make_y_graph(Ref<Curve> curve) {
	Ref<VoxelGeneratorGraph> generator;
	generator.instantiate();
	Ref<VoxelGraphFunction> g = generator->get_main_function();
	const uint32_t n_y = g->create_node(VoxelGraphFunction::NODE_INPUT_Y, Vector2());
	const uint32_t n_out = g->create_node(VoxelGraphFunction::NODE_OUTPUT_SDF, Vector2());
	if (curve.is_valid()) {
		const uint32_t n_curve = g->create_node(VoxelGraphFunction::NODE_CURVE, Vector2());
		g->set_node_param(n_curve, 0, curve);
		g->add_connection(n_y, 0, n_curve, 0);
		g->add_connection(n_curve, 0, n_out, 0);
	} else {
		g->add_connection(n_y, 0, n_out, 0);
	}
	return generator;
}

// Same count as the GPU result, so the caller can compare entries directly
std::vector<float> sample_cpu_along_y(VoxelGeneratorGraph &generator, const std::vector<float> &ys) {
	const size_t count = ys.size();
	std::vector<float> xs(count, 0.f);
	std::vector<float> zs(count, 0.f);
	std::vector<float> out(count, 0.f);
	generator.generate_series(
			Span<const float>(xs.data(), count),
			Span<const float>(ys.data(), count),
			Span<const float>(zs.data(), count),
			VoxelBuffer::CHANNEL_SDF,
			Span<float>(out.data(), count),
			Vector3f(-64.f, -1.f, -64.f),
			Vector3f(64.f, 1.f, 64.f)
	);
	return out;
}

} // namespace

// Requirements: WRLD-36
void test_debug_sample_gpu_input_y() {
	Ref<VoxelGeneratorGraph> generator = make_y_graph(Ref<Curve>());
	ZN_TEST_ASSERT(generator->compile(true).success);

	const float ys[] = { -3.5f, -0.25f, 0.f, 0.125f, 0.5f, 0.75f, 1.f, 2.5f };
	PackedVector3Array positions;
	for (float y : ys) {
		positions.push_back(Vector3(1.f, y, -2.f));
	}

	const PackedFloat32Array values = generator->debug_sample_gpu(positions);
	if (!has_rendering_device()) {
		// Without a RenderingDevice the call fails cleanly with an empty result and an error
		ZN_TEST_ASSERT(values.size() == 0);
		return;
	}
	ZN_TEST_ASSERT(values.size() == positions.size());
	for (int i = 0; i < values.size(); ++i) {
		ZN_TEST_ASSERT(std::abs(values[i] - positions[i].y) <= 1e-6f);
	}
}

// Requirements: WRLD-36
void test_debug_sample_gpu_curve_matches_cpu() {
	Ref<Curve> curve;
	curve.instantiate();
	curve->add_point(Vector2(0.f, 0.f));
	curve->add_point(Vector2(0.5f, 1.f));
	curve->add_point(Vector2(1.f, 0.25f));

	Ref<VoxelGeneratorGraph> generator = make_y_graph(curve);
	ZN_TEST_ASSERT(generator->compile(true).success);

	std::vector<float> ys;
	PackedVector3Array positions;
	for (int i = 0; i <= 16; ++i) {
		const float y = float(i) / 16.f;
		ys.push_back(y);
		positions.push_back(Vector3(0.f, y, 0.f));
	}

	const PackedFloat32Array values = generator->debug_sample_gpu(positions);
	if (!has_rendering_device()) {
		ZN_TEST_ASSERT(values.size() == 0);
		return;
	}
	ZN_TEST_ASSERT(values.size() == positions.size());

	// The GPU samples a texture with linear filtering, so allow for the difference from the CPU evaluation
	const std::vector<float> cpu = sample_cpu_along_y(**generator, ys);
	for (int i = 0; i < values.size(); ++i) {
		ZN_TEST_ASSERT(std::abs(values[i] - cpu[size_t(i)]) <= 0.02f);
	}
}

// Requirements: WRLD-36
void test_debug_sample_gpu_empty_input() {
	Ref<VoxelGeneratorGraph> generator = make_y_graph(Ref<Curve>());
	ZN_TEST_ASSERT(generator->compile(true).success);
	ZN_TEST_ASSERT(generator->debug_sample_gpu(PackedVector3Array()).size() == 0);
}

} // namespace zylann::voxel::tests
