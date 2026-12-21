#include "test_debug_sample_gpu.h"
#include "../../generators/graph/voxel_generator_graph.h"
#include "../../generators/graph/voxel_graph_function.h"
#include "../../storage/voxel_buffer.h"
#include "../../util/godot/classes/curve.h"
#include "../../util/godot/classes/rendering_device.h"
#include "../../util/godot/classes/rendering_server.h"
#include "../../util/testing/test_macros.h"
#include <cmath>
#include <thread>
#include <vector>

namespace zylann::voxel::tests {

using namespace pg;

namespace {

// Without GPU support the call always returns an empty array, so the GPU tests take their empty-result branch
bool has_rendering_device() {
#ifdef VOXEL_ENABLE_GPU
	RenderingServer *rs = RenderingServer::get_singleton();
	return rs != nullptr && rs->is_on_render_thread() && rs->get_rendering_device() != nullptr;
#else
	return false;
#endif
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

// Requirements: WRLD-36
void test_debug_sample_gpu_multiple_work_groups() {
	// 4 work groups of 64, the last one partly filled. Each output must belong to its own position.
	Ref<VoxelGeneratorGraph> generator = make_y_graph(Ref<Curve>());
	ZN_TEST_ASSERT(generator->compile(true).success);

	const int count = 200;
	PackedVector3Array positions;
	for (int i = 0; i < count; ++i) {
		positions.push_back(Vector3(float(i), float(i) * 0.01f - 1.f, float(-i)));
	}

	const PackedFloat32Array values = generator->debug_sample_gpu(positions);
	if (!has_rendering_device()) {
		ZN_TEST_ASSERT(values.size() == 0);
		return;
	}
	ZN_TEST_ASSERT(values.size() == count);
	for (int i = 0; i < count; ++i) {
		ZN_TEST_ASSERT(std::abs(values[i] - positions[i].y) <= 1e-6f);
	}
}

// Requirements: WRLD-36
void test_debug_sample_gpu_off_render_thread() {
	// A thread created here is not the render thread, so the call must fail cleanly with no results
	Ref<VoxelGeneratorGraph> generator = make_y_graph(Ref<Curve>());
	ZN_TEST_ASSERT(generator->compile(true).success);

	PackedVector3Array positions;
	positions.push_back(Vector3(0.f, 0.5f, 0.f));

	size_t result_size = 1;
	std::thread worker([&generator, &positions, &result_size]() {
		result_size = size_t(generator->debug_sample_gpu(positions).size());
	});
	worker.join();
	ZN_TEST_ASSERT(result_size == 0);
}

// Requirements: WRLD-36
void test_debug_sample_gpu_work_group_limit() {
	// Positions beyond the device's work group limit must be refused with an empty result, not zeros.
	Ref<VoxelGeneratorGraph> generator = make_y_graph(Ref<Curve>());
	ZN_TEST_ASSERT(generator->compile(true).success);

	uint64_t max_group_count = 0;
	if (has_rendering_device()) {
		max_group_count = RenderingServer::get_singleton()->get_rendering_device()->limit_get(
				RenderingDevice::LIMIT_MAX_COMPUTE_WORKGROUP_COUNT_X
		);
	}
	// Enough positions to need one more group than the limit allows. Skipped when the limit is too large to build here.
	const uint64_t group_size = 64;
	const bool testable = has_rendering_device() && max_group_count < (uint64_t(1) << 20);
	const uint64_t count = testable ? (max_group_count + 1) * group_size : 0;
	if (!testable) {
		ZN_TEST_ASSERT(generator->debug_sample_gpu(PackedVector3Array()).size() == 0);
		return;
	}

	PackedVector3Array positions;
	positions.resize(int(count));
	const PackedFloat32Array values = generator->debug_sample_gpu(positions);
	ZN_TEST_ASSERT(values.size() == 0);
}

} // namespace zylann::voxel::tests
