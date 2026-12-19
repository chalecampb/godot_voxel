#include "test_cached_2d.h"
#include "../../generators/graph/cached_2d_field.h"
#include "../../generators/graph/voxel_generator_graph.h"
#include "../../util/containers/std_vector.h"
#include "../../util/math/interval.h"
#include "../../util/testing/test_macros.h"
#include <atomic>
#include <cmath>
#include <thread>

namespace zylann::voxel::tests {

using namespace pg;

namespace {

// Test function evaluated at lattice nodes
float test_function(float x, float z) {
	return x * x + 3.f * z;
}

// Evaluator used by Cached2DField: out[i] = f(x[i], z[i])
struct TestEvaluator {
	void operator()(Span<const float> x, Span<const float> z, Span<float> out) const {
		for (size_t i = 0; i < x.size(); ++i) {
			out[i] = test_function(x[i], z[i]);
		}
	}
};

float lerp(float a, float b, float t) {
	return a * (1.f - t) + b * t;
}

// Bilinear value from the lattice contract in the design (section 4): node (i, k) is f(i * s, k * s)
float reference_bilinear(float x, float z, float spacing) {
	const float limit = 8388608.f;
	float cx = x / spacing;
	if (!(cx >= -limit)) {
		cx = -limit;
	}
	if (cx > limit) {
		cx = limit;
	}
	float cz = z / spacing;
	if (!(cz >= -limit)) {
		cz = -limit;
	}
	if (cz > limit) {
		cz = limit;
	}
	const int i = int(std::floor(cx));
	const int k = int(std::floor(cz));
	const float wx = cx - std::floor(cx);
	const float wz = cz - std::floor(cz);
	auto n = [spacing](int ii, int kk) {
		return test_function(float(ii) * spacing, float(kk) * spacing);
	};
	const float a = wx > 0.f ? lerp(n(i, k), n(i + 1, k), wx) : n(i, k);
	const float b = wx > 0.f ? lerp(n(i, k + 1), n(i + 1, k + 1), wx) : n(i, k + 1);
	return wz > 0.f ? lerp(a, b, wz) : a;
}

void sample_points(Cached2DField &field, const StdVector<float> &xs, const StdVector<float> &zs, StdVector<float> &out) {
	out.resize(xs.size());
	field.sample(
			Span<const float>(xs.data(), xs.size()),
			Span<const float>(zs.data(), zs.size()),
			Span<float>(out.data(), out.size()),
			TestEvaluator()
	);
}

} // namespace

// Requirements: WRLD-36
void test_cached_2d_field_exact_at_lattice_points() {
	Cached2DField field(1.f, 65536);
	StdVector<float> xs;
	StdVector<float> zs;
	for (int z = -5; z <= 5; ++z) {
		for (int x = -5; x <= 5; ++x) {
			xs.push_back(float(x));
			zs.push_back(float(z));
		}
	}
	StdVector<float> out;
	sample_points(field, xs, zs, out);
	for (size_t i = 0; i < xs.size(); ++i) {
		ZN_TEST_ASSERT(out[i] == test_function(xs[i], zs[i]));
	}
	// Each distinct lattice node is evaluated once
	ZN_TEST_ASSERT(field.get_evaluated_node_count() == xs.size());
}

// Requirements: WRLD-36
void test_cached_2d_field_bilinear_between_nodes() {
	const float spacing = 0.5f;
	Cached2DField field(spacing, 65536);
	// Includes negative coordinates and points between lattice nodes on both axes
	const float samples[][2] = {
		{ 0.25f, 0.75f }, { -0.25f, 0.1f }, { 1.3f, -2.7f }, { -3.9f, -0.6f }, { 0.5f, 0.2f }, { 2.f, 4.f }
	};
	for (const auto &p : samples) {
		StdVector<float> xs;
		StdVector<float> zs;
		xs.push_back(p[0]);
		zs.push_back(p[1]);
		StdVector<float> out;
		sample_points(field, xs, zs, out);
		const float expected = reference_bilinear(p[0], p[1], spacing);
		ZN_TEST_ASSERT(std::abs(out[0] - expected) <= 1e-5f * (1.f + std::abs(expected)));
	}
}

// Requirements: WRLD-36
void test_cached_2d_field_batch_order_independent() {
	const float spacing = 0.5f;
	StdVector<float> xs;
	StdVector<float> zs;
	for (int i = 0; i < 300; ++i) {
		xs.push_back(0.37f * float(i) - 40.f);
		zs.push_back(-0.23f * float(i) + 17.f);
	}

	Cached2DField forward(spacing, 65536);
	StdVector<float> out_forward;
	sample_points(forward, xs, zs, out_forward);

	// Reversed order in one call
	StdVector<float> rx(xs.rbegin(), xs.rend());
	StdVector<float> rz(zs.rbegin(), zs.rend());
	StdVector<float> out_reversed_raw;
	sample_points(forward, rx, rz, out_reversed_raw);

	// One sample at a time, on a fresh field
	Cached2DField single(spacing, 65536);
	StdVector<float> out_single;
	for (size_t i = 0; i < xs.size(); ++i) {
		StdVector<float> one_x;
		StdVector<float> one_z;
		one_x.push_back(xs[i]);
		one_z.push_back(zs[i]);
		StdVector<float> one_out;
		sample_points(single, one_x, one_z, one_out);
		out_single.push_back(one_out[0]);
	}

	for (size_t i = 0; i < xs.size(); ++i) {
		ZN_TEST_ASSERT(out_forward[i] == out_reversed_raw[xs.size() - 1 - i]);
		ZN_TEST_ASSERT(out_forward[i] == out_single[i]);
	}
}

// Requirements: WRLD-36
void test_cached_2d_field_reuses_nodes() {
	Cached2DField field(0.5f, 65536);
	StdVector<float> xs;
	StdVector<float> zs;
	for (int i = 0; i < 50; ++i) {
		xs.push_back(0.3f * float(i));
		zs.push_back(0.7f * float(i));
	}
	StdVector<float> out;
	sample_points(field, xs, zs, out);
	const uint64_t evaluated_first = field.get_evaluated_node_count();
	ZN_TEST_ASSERT(evaluated_first > 0);

	// Same samples again: every node is already cached
	StdVector<float> out_again;
	sample_points(field, xs, zs, out_again);
	ZN_TEST_ASSERT(field.get_evaluated_node_count() == evaluated_first);
	for (size_t i = 0; i < out.size(); ++i) {
		ZN_TEST_ASSERT(out[i] == out_again[i]);
	}
}

// Requirements: WRLD-36
void test_cached_2d_field_eviction_bounded_and_correct() {
	const float spacing = 0.5f;
	Cached2DField field(spacing, 16);

	// Hundreds of tiles of 8 x 8 nodes, far more than the 16 allowed
	StdVector<float> xs;
	StdVector<float> zs;
	for (int i = 0; i < 400; ++i) {
		xs.push_back(float(i) * 4.f * spacing + 0.1f);
		zs.push_back(float((i * 7) % 300) * 4.f * spacing + 0.3f);
	}
	StdVector<float> first;
	sample_points(field, xs, zs, first);
	ZN_TEST_ASSERT(field.get_tile_count() <= 16);

	// Evicted nodes are re-evaluated to the same values
	StdVector<float> second;
	sample_points(field, xs, zs, second);
	ZN_TEST_ASSERT(field.get_tile_count() <= 16);
	for (size_t i = 0; i < first.size(); ++i) {
		ZN_TEST_ASSERT(first[i] == second[i]);
	}
}

// Requirements: WRLD-36
void test_cached_2d_field_threads() {
	const float spacing = 0.5f;
	StdVector<float> xs;
	StdVector<float> zs;
	for (int i = 0; i < 2000; ++i) {
		xs.push_back(0.21f * float(i % 97) - 9.f);
		zs.push_back(0.17f * float(i % 83) - 4.f);
	}

	// Single-thread reference
	Cached2DField reference(spacing, 65536);
	StdVector<float> expected;
	sample_points(reference, xs, zs, expected);

	// Small capacity, overlapping areas, different batch sizes per thread
	Cached2DField shared(spacing, 16);
	std::atomic<int> mismatches{ 0 };
	StdVector<std::thread> threads;
	for (int t = 0; t < 8; ++t) {
		threads.push_back(std::thread([&, t]() {
			const size_t batch = size_t(16 << (t % 4));
			for (int pass = 0; pass < 3; ++pass) {
				for (size_t begin = 0; begin < xs.size(); begin += batch) {
					const size_t end = begin + batch < xs.size() ? begin + batch : xs.size();
					StdVector<float> bx(xs.begin() + begin, xs.begin() + end);
					StdVector<float> bz(zs.begin() + begin, zs.begin() + end);
					StdVector<float> out;
					sample_points(shared, bx, bz, out);
					for (size_t i = 0; i < out.size(); ++i) {
						if (out[i] != expected[begin + i]) {
							mismatches.fetch_add(1);
						}
					}
				}
			}
		}));
	}
	for (std::thread &th : threads) {
		th.join();
	}
	ZN_TEST_ASSERT(mismatches.load() == 0);
	ZN_TEST_ASSERT(shared.get_tile_count() <= 16);
}

// Requirements: WRLD-36
void test_cached_2d_field_node_range() {
	const float spacing = 0.5f;
	Cached2DField field(spacing, 65536);

	// Small box: the range contains every sample inside it
	const math::Interval x(0.1f, 3.9f);
	const math::Interval z(-2.2f, 1.4f);
	math::Interval range;
	ZN_TEST_ASSERT(field.try_get_node_range(x, z, range, TestEvaluator()));
	for (int iz = 0; iz <= 10; ++iz) {
		for (int ix = 0; ix <= 10; ++ix) {
			const float px = x.min + (x.max - x.min) * float(ix) / 10.f;
			const float pz = z.min + (z.max - z.min) * float(iz) / 10.f;
			StdVector<float> xs;
			StdVector<float> zs;
			xs.push_back(px);
			zs.push_back(pz);
			StdVector<float> out;
			sample_points(field, xs, zs, out);
			ZN_TEST_ASSERT(range.contains(out[0]));
		}
	}

	// Box above the 4096 node cap: no node range
	math::Interval big_range;
	ZN_TEST_ASSERT(!field.try_get_node_range(math::Interval(0.f, 1000.f), math::Interval(0.f, 1000.f), big_range, TestEvaluator()));

	// Infinite bounds: no node range
	math::Interval inf_range;
	ZN_TEST_ASSERT(!field.try_get_node_range(
			math::Interval(0.f, INFINITY), math::Interval(0.f, 1.f), inf_range, TestEvaluator()
	));
}

namespace {

// Evaluator returning a non-finite value at selected nodes, and finite values elsewhere
struct NonFiniteNodeEvaluator {
	float bad_value;

	void operator()(Span<const float> x, Span<const float> z, Span<float> out) const {
		for (size_t i = 0; i < x.size(); ++i) {
			out[i] = x[i] > 0.5f ? bad_value : test_function(x[i], z[i]);
		}
	}
};

} // namespace

// Requirements: WRLD-36
void test_cached_2d_field_node_range_rejects_non_finite_nodes() {
	// A non-finite node inside the box must not give a node range: the caller then analyses the function instead
	const math::Interval x(0.f, 1.f);
	const math::Interval z(0.f, 1.f);
	const float bad_values[] = { NAN, INFINITY, -INFINITY };
	for (float bad : bad_values) {
		Cached2DField field(0.5f, 65536);
		math::Interval range;
		ZN_TEST_ASSERT(!field.try_get_node_range(x, z, range, NonFiniteNodeEvaluator{ bad }));
	}
}

// Requirements: WRLD-36
void test_cached_2d_field_non_finite_inputs() {
	Cached2DField field(0.5f, 65536);
	StdVector<float> xs;
	StdVector<float> zs;
	xs.push_back(NAN);
	zs.push_back(1.f);
	xs.push_back(INFINITY);
	zs.push_back(-INFINITY);
	xs.push_back(-INFINITY);
	zs.push_back(NAN);
	StdVector<float> out;
	sample_points(field, xs, zs, out);
	for (float v : out) {
		ZN_TEST_ASSERT(std::isfinite(v));
	}
}

namespace {

// Function f(x, z) = x * x + z * factor, with inputs [X, Z] and output SDF.
Ref<VoxelGraphFunction> make_quadratic_function(float z_factor, uint32_t &out_z_factor_node) {
	Ref<VoxelGraphFunction> f;
	f.instantiate();
	const uint32_t n_x = f->create_node(VoxelGraphFunction::NODE_INPUT_X, Vector2());
	const uint32_t n_z = f->create_node(VoxelGraphFunction::NODE_INPUT_Z, Vector2());
	const uint32_t n_xx = f->create_node(VoxelGraphFunction::NODE_MULTIPLY, Vector2());
	out_z_factor_node = f->create_node(VoxelGraphFunction::NODE_MULTIPLY, Vector2());
	const uint32_t n_add = f->create_node(VoxelGraphFunction::NODE_ADD, Vector2());
	const uint32_t n_out = f->create_node(VoxelGraphFunction::NODE_OUTPUT_SDF, Vector2());
	f->add_connection(n_x, 0, n_xx, 0);
	f->add_connection(n_x, 0, n_xx, 1);
	f->set_node_default_input(out_z_factor_node, 1, z_factor);
	f->add_connection(n_z, 0, out_z_factor_node, 0);
	f->add_connection(n_xx, 0, n_add, 0);
	f->add_connection(out_z_factor_node, 0, n_add, 1);
	f->add_connection(n_add, 0, n_out, 0);
	f->auto_pick_inputs_and_outputs();
	return f;
}

// Main graph: X and Z feed a Cached2D node running `inner`, whose output goes to SDF.
Ref<VoxelGeneratorGraph> make_cached_generator(
		Ref<VoxelGraphFunction> inner,
		float spacing,
		int max_tiles,
		uint32_t &out_cached_node
) {
	Ref<VoxelGeneratorGraph> generator;
	generator.instantiate();
	Ref<VoxelGraphFunction> g = generator->get_main_function();
	const uint32_t n_x = g->create_node(VoxelGraphFunction::NODE_INPUT_X, Vector2());
	const uint32_t n_z = g->create_node(VoxelGraphFunction::NODE_INPUT_Z, Vector2());
	out_cached_node = g->create_node(VoxelGraphFunction::NODE_CACHED_2D, Vector2());
	const uint32_t n_out = g->create_node(VoxelGraphFunction::NODE_OUTPUT_SDF, Vector2());
	g->set_node_param(out_cached_node, 0, inner);
	g->set_node_param(out_cached_node, 1, spacing);
	g->set_node_param(out_cached_node, 2, max_tiles);
	g->add_connection(n_x, 0, out_cached_node, 0);
	g->add_connection(n_z, 0, out_cached_node, 1);
	g->add_connection(out_cached_node, 0, n_out, 0);
	return generator;
}

float sample_generator(VoxelGeneratorGraph &generator, float x, float z) {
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

} // namespace

// Requirements: WRLD-36
void test_cached_2d_node_exact_at_lattice_points() {
	uint32_t z_factor_node;
	Ref<VoxelGraphFunction> inner = make_quadratic_function(3.f, z_factor_node);
	uint32_t cached_node;
	Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, 1.f, 65536, cached_node);
	CompilationResult result = generator->compile(true);
	ZN_TEST_ASSERT(result.success);

	for (int z = -4; z <= 4; ++z) {
		for (int x = -4; x <= 4; ++x) {
			const float expected = float(x) * float(x) + 3.f * float(z);
			ZN_TEST_ASSERT(sample_generator(**generator, float(x), float(z)) == expected);
		}
	}
}

// Requirements: WRLD-36
void test_cached_2d_node_interpolates_between_nodes() {
	const float spacing = 0.5f;
	uint32_t z_factor_node;
	Ref<VoxelGraphFunction> inner = make_quadratic_function(3.f, z_factor_node);
	uint32_t cached_node;
	Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, spacing, 65536, cached_node);
	CompilationResult result = generator->compile(true);
	ZN_TEST_ASSERT(result.success);

	const float samples[][2] = { { 0.25f, 0.75f }, { -0.25f, 0.1f }, { 1.3f, -2.7f }, { -3.9f, -0.6f } };
	for (const auto &p : samples) {
		const float expected = reference_bilinear(p[0], p[1], spacing);
		const float actual = sample_generator(**generator, p[0], p[1]);
		ZN_TEST_ASSERT(std::abs(actual - expected) <= 1e-5f * (1.f + std::abs(expected)));
	}
}

// Requirements: WRLD-36
void test_cached_2d_node_rejects_invalid_setup() {
	uint32_t z_factor_node;
	uint32_t cached_node;
	const char *const shape_message = "must have inputs [InputX, InputZ] and exactly one output";

	// Null function: the generic compiler rejects null object parameters before compile_func runs
	{
		Ref<VoxelGeneratorGraph> generator = make_cached_generator(Ref<VoxelGraphFunction>(), 0.5f, 65536, cached_node);
		check_compile_error(**generator, cached_node, "does not inherit Resource");
	}
	// Spacing must be finite and above 0
	{
		Ref<VoxelGraphFunction> inner = make_quadratic_function(3.f, z_factor_node);
		Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, 0.f, 65536, cached_node);
		check_compile_error(**generator, cached_node, "spacing must be a finite number above 0");
	}
	// max_tiles must be at least 16
	{
		Ref<VoxelGraphFunction> inner = make_quadratic_function(3.f, z_factor_node);
		Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, 0.5f, 8, cached_node);
		check_compile_error(**generator, cached_node, "max_tiles must be at least 16");
	}
	// Inputs in the wrong order
	{
		Ref<VoxelGraphFunction> inner = make_quadratic_function(3.f, z_factor_node);
		StdVector<VoxelGraphFunction::Port> ins;
		ins.push_back(VoxelGraphFunction::Port(VoxelGraphFunction::NODE_INPUT_Z, ""));
		ins.push_back(VoxelGraphFunction::Port(VoxelGraphFunction::NODE_INPUT_X, ""));
		StdVector<VoxelGraphFunction::Port> outs;
		outs.push_back(VoxelGraphFunction::Port(VoxelGraphFunction::NODE_OUTPUT_SDF, ""));
		inner->set_io_definitions(Span<const VoxelGraphFunction::Port>(ins.data(), 2), Span<const VoxelGraphFunction::Port>(outs.data(), 1));
		Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, 0.5f, 65536, cached_node);
		check_compile_error(**generator, cached_node, shape_message);
	}
	// Two outputs
	{
		Ref<VoxelGraphFunction> inner = make_quadratic_function(3.f, z_factor_node);
		StdVector<VoxelGraphFunction::Port> ins;
		ins.push_back(VoxelGraphFunction::Port(VoxelGraphFunction::NODE_INPUT_X, ""));
		ins.push_back(VoxelGraphFunction::Port(VoxelGraphFunction::NODE_INPUT_Z, ""));
		StdVector<VoxelGraphFunction::Port> outs;
		outs.push_back(VoxelGraphFunction::Port(VoxelGraphFunction::NODE_OUTPUT_SDF, ""));
		outs.push_back(VoxelGraphFunction::Port(VoxelGraphFunction::NODE_OUTPUT_TYPE, ""));
		inner->set_io_definitions(Span<const VoxelGraphFunction::Port>(ins.data(), 2), Span<const VoxelGraphFunction::Port>(outs.data(), 2));
		Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, 0.5f, 65536, cached_node);
		check_compile_error(**generator, cached_node, shape_message);
	}
	// Three inputs
	{
		Ref<VoxelGraphFunction> inner = make_quadratic_function(3.f, z_factor_node);
		StdVector<VoxelGraphFunction::Port> ins;
		ins.push_back(VoxelGraphFunction::Port(VoxelGraphFunction::NODE_INPUT_X, ""));
		ins.push_back(VoxelGraphFunction::Port(VoxelGraphFunction::NODE_INPUT_Z, ""));
		ins.push_back(VoxelGraphFunction::Port(VoxelGraphFunction::NODE_INPUT_Y, ""));
		StdVector<VoxelGraphFunction::Port> outs;
		outs.push_back(VoxelGraphFunction::Port(VoxelGraphFunction::NODE_OUTPUT_SDF, ""));
		inner->set_io_definitions(Span<const VoxelGraphFunction::Port>(ins.data(), 3), Span<const VoxelGraphFunction::Port>(outs.data(), 1));
		Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, 0.5f, 65536, cached_node);
		check_compile_error(**generator, cached_node, shape_message);
	}
	// InputY used inside the function
	{
		Ref<VoxelGraphFunction> inner;
		inner.instantiate();
		const uint32_t n_x = inner->create_node(VoxelGraphFunction::NODE_INPUT_X, Vector2());
		const uint32_t n_z = inner->create_node(VoxelGraphFunction::NODE_INPUT_Z, Vector2());
		const uint32_t n_y = inner->create_node(VoxelGraphFunction::NODE_INPUT_Y, Vector2());
		const uint32_t n_out = inner->create_node(VoxelGraphFunction::NODE_OUTPUT_SDF, Vector2());
		(void)n_x;
		(void)n_z;
		inner->add_connection(n_y, 0, n_out, 0);
		StdVector<VoxelGraphFunction::Port> ins;
		ins.push_back(VoxelGraphFunction::Port(VoxelGraphFunction::NODE_INPUT_X, ""));
		ins.push_back(VoxelGraphFunction::Port(VoxelGraphFunction::NODE_INPUT_Z, ""));
		StdVector<VoxelGraphFunction::Port> outs;
		outs.push_back(VoxelGraphFunction::Port(VoxelGraphFunction::NODE_OUTPUT_SDF, ""));
		inner->set_io_definitions(Span<const VoxelGraphFunction::Port>(ins.data(), 2), Span<const VoxelGraphFunction::Port>(outs.data(), 1));
		Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, 0.5f, 65536, cached_node);
		check_compile_error(**generator, cached_node, "only InputX and InputZ may be used");
	}
	// Nested Cached2D
	{
		Ref<VoxelGraphFunction> quad = make_quadratic_function(3.f, z_factor_node);
		Ref<VoxelGraphFunction> inner;
		inner.instantiate();
		const uint32_t n_x = inner->create_node(VoxelGraphFunction::NODE_INPUT_X, Vector2());
		const uint32_t n_z = inner->create_node(VoxelGraphFunction::NODE_INPUT_Z, Vector2());
		const uint32_t n_c = inner->create_node(VoxelGraphFunction::NODE_CACHED_2D, Vector2());
		const uint32_t n_out = inner->create_node(VoxelGraphFunction::NODE_OUTPUT_SDF, Vector2());
		inner->set_node_param(n_c, 0, quad);
		inner->set_node_param(n_c, 1, 0.5f);
		inner->set_node_param(n_c, 2, 65536);
		inner->add_connection(n_x, 0, n_c, 0);
		inner->add_connection(n_z, 0, n_c, 1);
		inner->add_connection(n_c, 0, n_out, 0);
		inner->auto_pick_inputs_and_outputs();
		Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, 0.5f, 65536, cached_node);
		check_compile_error(**generator, cached_node, "nested Cached2D is not supported");
	}
}

// Requirements: WRLD-36
void test_cached_2d_node_reports_inner_compile_error() {
	// Powi with a negative power fails to compile inside the function
	Ref<VoxelGraphFunction> inner;
	inner.instantiate();
	const uint32_t n_x = inner->create_node(VoxelGraphFunction::NODE_INPUT_X, Vector2());
	const uint32_t n_z = inner->create_node(VoxelGraphFunction::NODE_INPUT_Z, Vector2());
	const uint32_t n_powi = inner->create_node(VoxelGraphFunction::NODE_POWI, Vector2());
	const uint32_t n_out = inner->create_node(VoxelGraphFunction::NODE_OUTPUT_SDF, Vector2());
	inner->set_node_param(n_powi, 0, -1);
	inner->add_connection(n_x, 0, n_powi, 0);
	inner->add_connection(n_powi, 0, n_out, 0);
	(void)n_z;
	inner->auto_pick_inputs_and_outputs();

	uint32_t cached_node;
	Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, 0.5f, 65536, cached_node);
	const CompilationResult result = generator->compile(true);
	ZN_TEST_ASSERT(!result.success);
	ZN_TEST_ASSERT(result.node_id == int(cached_node));
	ZN_TEST_ASSERT(result.message.find("Cached2D subgraph:") != -1);
	ZN_TEST_ASSERT(result.message.find("Power cannot be negative") != -1);
}

// Requirements: WRLD-36
void test_cached_2d_node_recompile_applies_function_edit() {
	uint32_t z_factor_node;
	Ref<VoxelGraphFunction> inner = make_quadratic_function(3.f, z_factor_node);
	uint32_t cached_node;
	Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, 1.f, 65536, cached_node);
	ZN_TEST_ASSERT(generator->compile(true).success);
	ZN_TEST_ASSERT(sample_generator(**generator, 2.f, 3.f) == 13.f);

	// Editing the function does not change values until the graph is compiled again
	inner->set_node_default_input(z_factor_node, 1, 5.f);
	ZN_TEST_ASSERT(sample_generator(**generator, 2.f, 3.f) == 13.f);

	ZN_TEST_ASSERT(generator->compile(true).success);
	ZN_TEST_ASSERT(sample_generator(**generator, 2.f, 3.f) == 19.f);
}

// Requirements: WRLD-36
void test_cached_2d_node_rejects_cycles() {
	// A function that uses itself
	{
		Ref<VoxelGraphFunction> f;
		f.instantiate();
		const uint32_t n = f->create_node(VoxelGraphFunction::NODE_CACHED_2D, Vector2());
		f->set_node_param(n, 0, f);
		Ref<Resource> param = f->get_node_param(n, 0);
		ZN_TEST_ASSERT(param.is_null());
	}
	// Indirect: A uses B, then B tries to use A
	{
		Ref<VoxelGraphFunction> a;
		a.instantiate();
		Ref<VoxelGraphFunction> b;
		b.instantiate();
		const uint32_t n_a = a->create_node(VoxelGraphFunction::NODE_CACHED_2D, Vector2());
		a->set_node_param(n_a, 0, b);
		const uint32_t n_b = b->create_node(VoxelGraphFunction::NODE_CACHED_2D, Vector2());
		b->set_node_param(n_b, 0, a);
		Ref<Resource> param = b->get_node_param(n_b, 0);
		ZN_TEST_ASSERT(param.is_null());
	}
}

// Requirements: WRLD-36
void test_cached_2d_node_save_load() {
	uint32_t z_factor_node;
	Ref<VoxelGraphFunction> inner = make_quadratic_function(3.f, z_factor_node);
	uint32_t cached_node;
	Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, 0.5f, 65536, cached_node);
	ZN_TEST_ASSERT(generator->compile(true).success);

	Ref<VoxelGeneratorGraph> loaded;
	loaded.instantiate();
	ZN_TEST_ASSERT(loaded->get_main_function()->load_graph_from_variant_data(
			generator->get_main_function()->get_graph_as_variant_data()
	));
	ZN_TEST_ASSERT(loaded->compile(true).success);

	const float samples[][2] = { { 0.25f, 0.75f }, { -3.1f, 2.2f }, { 4.f, -4.f } };
	for (const auto &p : samples) {
		ZN_TEST_ASSERT(sample_generator(**loaded, p[0], p[1]) == sample_generator(**generator, p[0], p[1]));
	}
}

// Requirements: WRLD-36
void test_cached_2d_node_range_is_sound() {
	uint32_t z_factor_node;
	Ref<VoxelGraphFunction> inner = make_quadratic_function(3.f, z_factor_node);
	uint32_t cached_node;
	Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, 0.5f, 65536, cached_node);
	ZN_TEST_ASSERT(generator->compile(true).success);

	// Small box: node range. Huge box: falls back to the analysis of the inner function.
	const Vector3i boxes[][2] = { { Vector3i(-8, 0, -8), Vector3i(8, 1, 8) },
								  { Vector3i(-1000, 0, -1000), Vector3i(1000, 1, 1000) } };
	for (const auto &box : boxes) {
		generator->debug_analyze_range(box[0], box[1], true);
		uint32_t addr;
		ZN_TEST_ASSERT(generator->try_get_output_port_address(ProgramGraph::PortLocation{ cached_node, 0 }, addr));
		const math::Interval range = generator->get_last_state_from_current_thread().get_range(addr);
		// A fixed grid of 65 x 65 samples per box keeps the huge box cheap
		const float step_x = float(box[1].x - box[0].x) / 64.f;
		const float step_z = float(box[1].z - box[0].z) / 64.f;
		for (int iz = 0; iz <= 64; ++iz) {
			for (int ix = 0; ix <= 64; ++ix) {
				const float x = float(box[0].x) + step_x * float(ix);
				const float z = float(box[0].z) + step_z * float(iz);
				ZN_TEST_ASSERT(range.contains(sample_generator(**generator, x, z)));
			}
		}
	}
}

// Requirements: WRLD-36
void test_cached_2d_node_multiple_and_constant() {
	// First node: quadratic function. Second node: constant function.
	uint32_t z_factor_node;
	Ref<VoxelGraphFunction> quad = make_quadratic_function(3.f, z_factor_node);

	Ref<VoxelGraphFunction> constant;
	constant.instantiate();
	const uint32_t c_x = constant->create_node(VoxelGraphFunction::NODE_INPUT_X, Vector2());
	const uint32_t c_z = constant->create_node(VoxelGraphFunction::NODE_INPUT_Z, Vector2());
	const uint32_t c_const = constant->create_node(VoxelGraphFunction::NODE_CONSTANT, Vector2());
	const uint32_t c_out = constant->create_node(VoxelGraphFunction::NODE_OUTPUT_SDF, Vector2());
	constant->set_node_param(c_const, 0, 2.5f);
	constant->add_connection(c_const, 0, c_out, 0);
	(void)c_x;
	(void)c_z;
	StdVector<VoxelGraphFunction::Port> ins;
	ins.push_back(VoxelGraphFunction::Port(VoxelGraphFunction::NODE_INPUT_X, ""));
	ins.push_back(VoxelGraphFunction::Port(VoxelGraphFunction::NODE_INPUT_Z, ""));
	StdVector<VoxelGraphFunction::Port> outs;
	outs.push_back(VoxelGraphFunction::Port(VoxelGraphFunction::NODE_OUTPUT_SDF, ""));
	constant->set_io_definitions(Span<const VoxelGraphFunction::Port>(ins.data(), 2), Span<const VoxelGraphFunction::Port>(outs.data(), 1));

	Ref<VoxelGeneratorGraph> generator;
	generator.instantiate();
	Ref<VoxelGraphFunction> g = generator->get_main_function();
	const uint32_t n_x = g->create_node(VoxelGraphFunction::NODE_INPUT_X, Vector2());
	const uint32_t n_z = g->create_node(VoxelGraphFunction::NODE_INPUT_Z, Vector2());
	const uint32_t n_c1 = g->create_node(VoxelGraphFunction::NODE_CACHED_2D, Vector2());
	const uint32_t n_c2 = g->create_node(VoxelGraphFunction::NODE_CACHED_2D, Vector2());
	const uint32_t n_add = g->create_node(VoxelGraphFunction::NODE_ADD, Vector2());
	const uint32_t n_out = g->create_node(VoxelGraphFunction::NODE_OUTPUT_SDF, Vector2());
	g->set_node_param(n_c1, 0, quad);
	g->set_node_param(n_c1, 1, 1.f);
	g->set_node_param(n_c2, 0, constant);
	g->set_node_param(n_c2, 1, 0.5f);
	g->add_connection(n_x, 0, n_c1, 0);
	g->add_connection(n_z, 0, n_c1, 1);
	g->add_connection(n_x, 0, n_c2, 0);
	g->add_connection(n_z, 0, n_c2, 1);
	g->add_connection(n_c1, 0, n_add, 0);
	g->add_connection(n_c2, 0, n_add, 1);
	g->add_connection(n_add, 0, n_out, 0);

	ZN_TEST_ASSERT(generator->compile(true).success);
	// The quadratic node has spacing 1, so these samples are lattice points where its value is exact
	const float samples[][2] = { { 2.f, 3.f }, { -1.f, 0.f }, { 0.f, -2.f } };
	for (const auto &p : samples) {
		const float expected = test_function(p[0], p[1]) + 2.5f;
		ZN_TEST_ASSERT(std::abs(sample_generator(**generator, p[0], p[1]) - expected) < 1e-5f);
	}
}

// Requirements: WRLD-36
void test_cached_2d_node_block_order_independent() {
	const float spacing = 0.5f;
	uint32_t z_factor_node_a;
	uint32_t z_factor_node_b;
	Ref<VoxelGraphFunction> inner_a = make_quadratic_function(3.f, z_factor_node_a);
	Ref<VoxelGraphFunction> inner_b = make_quadratic_function(3.f, z_factor_node_b);
	uint32_t cached_a;
	uint32_t cached_b;
	Ref<VoxelGeneratorGraph> forward = make_cached_generator(inner_a, spacing, 65536, cached_a);
	Ref<VoxelGeneratorGraph> reversed = make_cached_generator(inner_b, spacing, 65536, cached_b);
	ZN_TEST_ASSERT(forward->compile(true).success);
	ZN_TEST_ASSERT(reversed->compile(true).success);

	const unsigned int count = 300;
	StdVector<float> xs;
	StdVector<float> zs;
	for (unsigned int i = 0; i < count; ++i) {
		xs.push_back(0.37f * float(i) - 40.f);
		zs.push_back(-0.23f * float(i) + 17.f);
	}
	StdVector<float> out_forward(count);
	StdVector<float> out_reversed(count);
	const Vector3f min_pos(-64.f, -1.f, -64.f);
	const Vector3f max_pos(64.f, 1.f, 64.f);
	const StdVector<float> ys(count, 0.f);

	// Several calls per generator, of different sizes: the forward generator goes through the chunks in order,
	// the reversed one through them in reverse order, each chunk's positions also in reverse.
	const unsigned int forward_chunk = 37;
	const unsigned int reversed_chunk = 43;
	for (unsigned int begin = 0; begin < count; begin += forward_chunk) {
		const unsigned int n = begin + forward_chunk <= count ? forward_chunk : count - begin;
		forward->generate_series(
				Span<const float>(xs.data() + begin, n),
				Span<const float>(ys.data() + begin, n),
				Span<const float>(zs.data() + begin, n),
				VoxelBuffer::CHANNEL_SDF,
				Span<float>(out_forward.data() + begin, n),
				min_pos,
				max_pos
		);
	}
	// Reversed generator: chunks visited from the end, each chunk filled from its own reversed positions
	const unsigned int chunk_count = (count + reversed_chunk - 1) / reversed_chunk;
	for (unsigned int c = chunk_count; c-- > 0;) {
		const unsigned int begin = c * reversed_chunk;
		const unsigned int n = begin + reversed_chunk <= count ? reversed_chunk : count - begin;
		StdVector<float> cx(xs.begin() + begin, xs.begin() + begin + n);
		StdVector<float> cz(zs.begin() + begin, zs.begin() + begin + n);
		StdVector<float> cy(n, 0.f);
		StdVector<float> cx_rev(cx.rbegin(), cx.rend());
		StdVector<float> cz_rev(cz.rbegin(), cz.rend());
		StdVector<float> cvalues(n);
		reversed->generate_series(
				Span<const float>(cx_rev.data(), n),
				Span<const float>(cy.data(), n),
				Span<const float>(cz_rev.data(), n),
				VoxelBuffer::CHANNEL_SDF,
				Span<float>(cvalues.data(), n),
				min_pos,
				max_pos
		);
		// cvalues[j] is the value at position begin + (n - 1 - j)
		for (unsigned int j = 0; j < n; ++j) {
			out_reversed[begin + (n - 1 - j)] = cvalues[j];
		}
	}
	for (unsigned int i = 0; i < count; ++i) {
		ZN_TEST_ASSERT(out_forward[i] == out_reversed[i]);
	}
}

#ifdef VOXEL_ENABLE_GPU

// Requirements: WRLD-36
void test_cached_2d_node_shader_equals_function_expansion() {
	uint32_t z_factor_node;
	Ref<VoxelGraphFunction> inner = make_quadratic_function(3.f, z_factor_node);

	uint32_t cached_node;
	Ref<VoxelGeneratorGraph> cached_generator = make_cached_generator(inner, 0.5f, 65536, cached_node);

	// Same inner function called through a plain function node
	Ref<VoxelGeneratorGraph> direct_generator;
	direct_generator.instantiate();
	Ref<VoxelGraphFunction> direct_main = direct_generator->get_main_function();
	const uint32_t d_x = direct_main->create_node(VoxelGraphFunction::NODE_INPUT_X, Vector2());
	const uint32_t d_z = direct_main->create_node(VoxelGraphFunction::NODE_INPUT_Z, Vector2());
	const uint32_t d_fn = direct_main->create_node(VoxelGraphFunction::NODE_FUNCTION, Vector2());
	const uint32_t d_out = direct_main->create_node(VoxelGraphFunction::NODE_OUTPUT_SDF, Vector2());
	direct_main->set_node_param(d_fn, 0, inner);
	direct_main->add_connection(d_x, 0, d_fn, 0);
	direct_main->add_connection(d_z, 0, d_fn, 1);
	direct_main->add_connection(d_fn, 0, d_out, 0);

	const VoxelGraphFunction::ShaderResult cached_shader = cached_generator->get_main_function()->get_shader_source();
	const VoxelGraphFunction::ShaderResult direct_shader = direct_main->get_shader_source();
	ZN_TEST_ASSERT(cached_shader.compilation.success);
	ZN_TEST_ASSERT(direct_shader.compilation.success);
	ZN_TEST_ASSERT(cached_shader.code_utf8.size() > 0);
	ZN_TEST_ASSERT(cached_shader.code_utf8 == direct_shader.code_utf8);
}

// Requirements: WRLD-36
void test_cached_2d_node_shader_inside_function() {
	uint32_t z_factor_node;
	Ref<VoxelGraphFunction> inner = make_quadratic_function(3.f, z_factor_node);

	// A function whose body is a Cached2D node, used by a main graph through a function node
	Ref<VoxelGraphFunction> wrapper;
	wrapper.instantiate();
	const uint32_t w_x = wrapper->create_node(VoxelGraphFunction::NODE_INPUT_X, Vector2());
	const uint32_t w_z = wrapper->create_node(VoxelGraphFunction::NODE_INPUT_Z, Vector2());
	const uint32_t w_cached = wrapper->create_node(VoxelGraphFunction::NODE_CACHED_2D, Vector2());
	const uint32_t w_out = wrapper->create_node(VoxelGraphFunction::NODE_OUTPUT_SDF, Vector2());
	wrapper->set_node_param(w_cached, 0, inner);
	wrapper->set_node_param(w_cached, 1, 0.5f);
	wrapper->add_connection(w_x, 0, w_cached, 0);
	wrapper->add_connection(w_z, 0, w_cached, 1);
	wrapper->add_connection(w_cached, 0, w_out, 0);
	wrapper->auto_pick_inputs_and_outputs();

	Ref<VoxelGeneratorGraph> generator;
	generator.instantiate();
	Ref<VoxelGraphFunction> main = generator->get_main_function();
	const uint32_t m_x = main->create_node(VoxelGraphFunction::NODE_INPUT_X, Vector2());
	const uint32_t m_z = main->create_node(VoxelGraphFunction::NODE_INPUT_Z, Vector2());
	const uint32_t m_fn = main->create_node(VoxelGraphFunction::NODE_FUNCTION, Vector2());
	const uint32_t m_out = main->create_node(VoxelGraphFunction::NODE_OUTPUT_SDF, Vector2());
	main->set_node_param(m_fn, 0, wrapper);
	main->add_connection(m_x, 0, m_fn, 0);
	main->add_connection(m_z, 0, m_fn, 1);
	main->add_connection(m_fn, 0, m_out, 0);

	const VoxelGraphFunction::ShaderResult shader = main->get_shader_source();
	ZN_TEST_ASSERT(shader.compilation.success);
	ZN_TEST_ASSERT(shader.code_utf8.size() > 0);
}

#endif // VOXEL_ENABLE_GPU

} // namespace zylann::voxel::tests
