#include "test_cached_2d.h"
#include "../../generators/graph/cached_2d_field.h"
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
	ZN_TEST_ASSERT(shared.get_tile_count() <= 16 * 16);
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

} // namespace zylann::voxel::tests
