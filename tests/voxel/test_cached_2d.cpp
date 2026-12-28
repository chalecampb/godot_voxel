#include "test_cached_2d.h"
#include "../../generators/graph/cached_2d_cache.h"
#include "../../generators/graph/voxel_generator_graph.h"
#include "../../storage/voxel_buffer.h"
#include "../../util/containers/std_vector.h"
#include "../../util/math/interval.h"
#include "../../util/thread/mutex.h"
#include "../../util/testing/test_macros.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <functional>
#include <thread>

namespace zylann::voxel::tests {

using namespace pg;

namespace {

typedef std::function<float(float, float)> Field;

// Evaluator of a test field. Counts evaluated positions, and those strictly inside a chosen tile.
class FieldEvaluator : public Cached2DCache::Evaluator {
public:
	explicit FieldEvaluator(Field field) : _field(field) {}

	void evaluate(Span<const float> x, Span<const float> z, Span<float> out) const override {
		for (size_t i = 0; i < x.size(); ++i) {
			out[i] = _field(x[i], z[i]);
			const float tile = float(Cached2DCache::TILE_SIZE);
			if (x[i] > _watch_x0 && x[i] < _watch_x0 + tile && z[i] > _watch_z0 && z[i] < _watch_z0 + tile) {
				_watched.fetch_add(1);
				MutexLock lock(_positions_mutex);
				_watched_positions.push_back(std::make_pair(x[i], z[i]));
			}
		}
		_total.fetch_add(x.size());
	}

	uint64_t get_total() const {
		return _total.load();
	}

	// Counts evaluations strictly inside the tile whose corner is (x0, z0)
	void watch_tile(float x0, float z0) {
		_watch_x0 = x0;
		_watch_z0 = z0;
	}

	uint64_t get_watched() const {
		return _watched.load();
	}

	// Number of different positions evaluated strictly inside the watched tile
	uint64_t get_watched_distinct() const {
		MutexLock lock(_positions_mutex);
		StdVector<std::pair<float, float>> copy = _watched_positions;
		std::sort(copy.begin(), copy.end());
		return uint64_t(std::unique(copy.begin(), copy.end()) - copy.begin());
	}

private:
	Field _field;
	float _watch_x0 = 1e30f;
	float _watch_z0 = 1e30f;
	mutable std::atomic<uint64_t> _total{ 0 };
	mutable std::atomic<uint64_t> _watched{ 0 };
	mutable Mutex _positions_mutex;
	mutable StdVector<std::pair<float, float>> _watched_positions;
};

Cached2DCache::Params make_params(float tolerance, int max_level, size_t max_bytes) {
	Cached2DCache::Params p;
	p.tolerance = tolerance;
	p.max_level = max_level;
	p.max_bytes = max_bytes;
	return p;
}

const size_t BIG_BUDGET = size_t(256) * 1024 * 1024;

float plane_field(float x, float z) {
	return 0.01f * x + 0.02f * z;
}

// A cliff: rises by 6 m between x = 19 and x = 21
float cliff_field(float x, float) {
	const float t = std::min(1.f, std::max(0.f, (x - 19.f) / 2.f));
	return 6.f * t * t * (3.f - 2.f * t);
}

// A broad bump that is steep over tiles (1, 0) and (2, 0) and flat elsewhere
float bump_field(float x, float z) {
	const float dx = x - 19.f;
	const float dz = z - 4.f;
	return 3.f * std::exp(-(dx * dx + dz * dz) / (2.f * 2.5f * 2.5f));
}

// Mixed relief used for determinism checks: bump, cliff and gentle waves
float rough_field(float x, float z) {
	return bump_field(x, z) + 0.5f * cliff_field(x, z) + 0.8f * std::sin(0.11f * x) * std::cos(0.07f * z) +
			2.f * bump_field(0.5f * x + 9.f, z + 5.f);
}

// Surface error of `cache` against `field` on a dense grid: |dh| / sqrt(1 + slope^2)
float max_surface_error(const Cached2DCache &cache, const Field &field, float x0, float z0, float x1, float z1, float step) {
	const float h = 1.f / 64.f;
	float worst = 0.f;
	StdVector<float> xs;
	StdVector<float> zs;
	for (float z = z0; z < z1; z += step) {
		for (float x = x0; x < x1; x += step) {
			xs.push_back(x);
			zs.push_back(z);
		}
	}
	StdVector<float> out(xs.size());
	cache.sample(
			Span<const float>(xs.data(), xs.size()), Span<const float>(zs.data(), zs.size()), Span<float>(out.data(), out.size())
	);
	for (size_t i = 0; i < xs.size(); ++i) {
		const float exact = field(xs[i], zs[i]);
		const float gx = (field(xs[i] + h, zs[i]) - field(xs[i] - h, zs[i])) / (2.f * h);
		const float gz = (field(xs[i], zs[i] + h) - field(xs[i], zs[i] - h)) / (2.f * h);
		const float err = std::abs(out[i] - exact) / std::sqrt(1.f + gx * gx + gz * gz);
		worst = std::max(worst, err);
	}
	return worst;
}

float sample_one(const Cached2DCache &cache, float x, float z) {
	float out = 0.f;
	cache.sample(Span<const float>(&x, 1), Span<const float>(&z, 1), Span<float>(&out, 1));
	return out;
}

// Deterministic positions spread over [-40, 70] x [-40, 70], including tile edges and corners
void make_positions(StdVector<float> &xs, StdVector<float> &zs, unsigned int count) {
	uint32_t s = 12345u;
	auto next = [&s]() {
		s = s * 1664525u + 1013904223u;
		return float(s >> 8) / float(1u << 24);
	};
	for (unsigned int i = 0; i < count; ++i) {
		float x = -40.f + 110.f * next();
		float z = -40.f + 110.f * next();
		if (i % 7 == 0) {
			x = std::floor(x / 8.f) * 8.f;
		}
		if (i % 11 == 0) {
			z = std::floor(z / 8.f) * 8.f;
		}
		xs.push_back(x);
		zs.push_back(z);
	}
}

bool same_bits(const StdVector<float> &a, const StdVector<float> &b) {
	return a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * sizeof(float)) == 0;
}

} // namespace

// Requirements: WRLD-36
void test_cached_2d_cache_levels_follow_the_function() {
	// A plane is reproduced by the coarsest lattice
	{
		FieldEvaluator evaluator(plane_field);
		Cached2DCache cache(evaluator, make_params(0.07f, 3, BIG_BUDGET));
		for (float z = 0.5f; z < 40.f; z += 7.f) {
			for (float x = 0.5f; x < 40.f; x += 7.f) {
				ZN_TEST_ASSERT(cache.get_level_at(x, z) == 0);
			}
		}
	}
	// A cliff needs finer tiles where it is, and not elsewhere
	{
		FieldEvaluator evaluator(cliff_field);
		Cached2DCache cache(evaluator, make_params(0.07f, 3, BIG_BUDGET));
		ZN_TEST_ASSERT(cache.get_level_at(20.f, 4.f) >= 1);
		ZN_TEST_ASSERT(cache.get_level_at(4.f, 4.f) == 0);
		ZN_TEST_ASSERT(cache.get_level_at(36.f, 4.f) == 0);
	}
	// The level cap is respected
	for (int cap = 0; cap <= 2; ++cap) {
		FieldEvaluator evaluator(cliff_field);
		Cached2DCache cache(evaluator, make_params(0.001f, cap, BIG_BUDGET));
		ZN_TEST_ASSERT(cache.get_level_at(20.f, 4.f) == cap);
	}
	// A tighter tolerance never gives a coarser tile
	{
		FieldEvaluator evaluator(bump_field);
		Cached2DCache loose(evaluator, make_params(0.2f, 3, BIG_BUDGET));
		Cached2DCache tight(evaluator, make_params(0.01f, 3, BIG_BUDGET));
		for (float x = 4.f; x < 36.f; x += 8.f) {
			ZN_TEST_ASSERT(tight.get_level_at(x, 4.f) >= loose.get_level_at(x, 4.f));
		}
	}
}

// Requirements: WRLD-36
void test_cached_2d_cache_finest_level_halves_the_error_at_a_step() {
	// A jump narrower than the finest cell cannot be followed. A finer lattice makes the blur around it narrower.
	const Field step = [](float x, float) { return x < 20.03f ? 0.f : 3.f; };
	float worst[2];
	for (int k = 0; k < 2; ++k) {
		FieldEvaluator evaluator(step);
		Cached2DCache cache(evaluator, make_params(0.01f, 3 + k, BIG_BUDGET));
		ZN_TEST_ASSERT(cache.get_level_at(20.5f, 4.f) == 3 + k);
		worst[k] = 0.f;
		for (float x = 19.9f; x < 20.2f; x += 1.f / 256.f) {
			worst[k] = std::max(worst[k], std::abs(sample_one(cache, x, 4.f) - step(x, 4.f)));
		}
	}
	// The step stays inside the 1.5 m budget of isolated edges only if the finer level is available
	ZN_TEST_ASSERT(worst[1] < worst[0]);
	ZN_TEST_ASSERT(worst[1] <= 1.6f);
}

// Requirements: WRLD-36
void test_cached_2d_cache_global_stats_count_tiles() {
	FieldEvaluator evaluator(plane_field);
	Cached2DCache cache(evaluator, make_params(0.07f, 3, BIG_BUDGET));
	Cached2DCache::reset_global_peak();
	const Cached2DCache::Stats before = Cached2DCache::get_global_stats();
	ZN_TEST_ASSERT(before.tiles_built == 0);
	ZN_TEST_ASSERT(before.node_evaluations == 0);
	const uint64_t live_before = before.live_bytes;
	sample_one(cache, 4.f, 4.f);
	const Cached2DCache::Stats after = Cached2DCache::get_global_stats();
	// One stitched tile needs its own raw tile and the raw tiles of its four neighbours
	ZN_TEST_ASSERT(after.tiles_built == 5);
	ZN_TEST_ASSERT(after.tiles_per_level[0] == 5);
	// A smooth tile costs its 5 x 5 lattice plus the 9 x 9 refinement check, and the second stage is skipped
	ZN_TEST_ASSERT(after.node_evaluations == 5 * 81);
	ZN_TEST_ASSERT(after.second_stage_runs[0] == 0);
	ZN_TEST_ASSERT(after.second_stage_skips[0] == 5);
	ZN_TEST_ASSERT(after.live_bytes > live_before);
	ZN_TEST_ASSERT(after.peak_bytes >= after.live_bytes);
}

// Requirements: WRLD-36
void test_cached_2d_cache_never_evaluates_a_position_twice_in_a_tile() {
	int deepest = 0;
	for (int tx = 1; tx < 14; ++tx) {
		FieldEvaluator evaluator(rough_field);
		const float x0 = float(tx * Cached2DCache::TILE_SIZE);
		const float z0 = float(2 * Cached2DCache::TILE_SIZE);
		evaluator.watch_tile(x0, z0);
		Cached2DCache cache(evaluator, make_params(0.02f, 4, BIG_BUDGET));
		sample_one(cache, x0 + 1.3f, z0 + 1.7f);
		deepest = std::max(deepest, cache.get_level_at(x0 + 1.3f, z0 + 1.7f));
		ZN_TEST_ASSERT(evaluator.get_watched() == evaluator.get_watched_distinct());
	}
	// The check only means something if some tile was refined beyond the first levels
	ZN_TEST_ASSERT(deepest >= 2);
}

// Requirements: WRLD-36
void test_cached_2d_cache_exact_at_whole_metres() {
	FieldEvaluator evaluator(rough_field);
	Cached2DCache cache(evaluator, make_params(0.07f, 3, BIG_BUDGET));
	for (int z = -20; z <= 40; z += 3) {
		for (int x = -20; x <= 50; x += 3) {
			ZN_TEST_ASSERT(sample_one(cache, float(x), float(z)) == rough_field(float(x), float(z)));
		}
	}
}

// Requirements: WRLD-36
void test_cached_2d_cache_stays_within_tolerance() {
	const float tolerance = 0.07f;
	// Smooth relief: the dense check stays within a small margin of the tolerance
	{
		FieldEvaluator evaluator(rough_field);
		Cached2DCache cache(evaluator, make_params(tolerance, 3, BIG_BUDGET));
		const float err = max_surface_error(cache, rough_field, 0.f, 0.f, 48.f, 24.f, 1.f / 16.f);
		ZN_TEST_ASSERT(err <= 1.25f * tolerance);
	}
	// Ridges narrower than a cell are found wherever they sit between nodes. Their width stays above what the finest level can follow within the tolerance (a ridge of width s peaks 2^-6 / s^2 off at level 3).
	for (int k = 0; k < 8; ++k) {
		const float ridge_x = 20.f + 0.0625f * float(k * 8 + 3);
		const Field ridge = [ridge_x](float x, float) {
			const float d = (x - ridge_x) / 0.25f;
			return 2.f * std::exp(-0.5f * d * d);
		};
		FieldEvaluator evaluator(ridge);
		Cached2DCache cache(evaluator, make_params(tolerance, 3, BIG_BUDGET));
		const float err = max_surface_error(cache, ridge, 8.f, 0.f, 40.f, 8.f, 1.f / 16.f);
		ZN_TEST_ASSERT(err <= 1.25f * tolerance);
	}
}

// Requirements: WRLD-36
void test_cached_2d_cache_tile_edges_are_continuous() {
	FieldEvaluator evaluator(bump_field);
	Cached2DCache cache(evaluator, make_params(0.02f, 3, BIG_BUDGET));

	// The test only means something if neighbouring tiles use different levels
	bool levels_differ = false;
	for (int tx = 0; tx < 5; ++tx) {
		const int a = cache.get_level_at(8.f * float(tx) + 1.f, 4.f);
		const int b = cache.get_level_at(8.f * float(tx + 1) + 1.f, 4.f);
		levels_differ = levels_differ || a != b;
	}
	ZN_TEST_ASSERT(levels_differ);

	// Slope of the bump is below 1, so a step of 2^-12 changes values by well under 5e-4 when there is no crack
	const float dx = 1.f / 4096.f;
	for (float edge = 8.f; edge <= 32.f; edge += 8.f) {
		for (float t = 0.f; t < 16.f; t += 0.25f) {
			ZN_TEST_ASSERT(std::abs(sample_one(cache, edge, t) - sample_one(cache, edge - dx, t)) <= 5e-4f);
			ZN_TEST_ASSERT(std::abs(sample_one(cache, t + 8.f, edge) - sample_one(cache, t + 8.f, edge - dx)) <= 5e-4f);
		}
	}
}

// Requirements: WRLD-36
void test_cached_2d_cache_is_deterministic() {
	StdVector<float> xs;
	StdVector<float> zs;
	make_positions(xs, zs, 3000);
	const size_t n = xs.size();

	// Reference: one cache, one batch
	FieldEvaluator reference_evaluator(rough_field);
	Cached2DCache reference_cache(reference_evaluator, make_params(0.07f, 3, BIG_BUDGET));
	StdVector<float> reference(n);
	reference_cache.sample(
			Span<const float>(xs.data(), n), Span<const float>(zs.data(), n), Span<float>(reference.data(), n)
	);
	// The reference is the function itself at whole metres, so a cache returning anything else cannot pass
	unsigned int whole_metre_count = 0;
	for (size_t i = 0; i < n; ++i) {
		if (xs[i] == std::floor(xs[i]) && zs[i] == std::floor(zs[i])) {
			ZN_TEST_ASSERT(reference[i] == rough_field(xs[i], zs[i]));
			++whole_metre_count;
		}
	}
	ZN_TEST_ASSERT(whole_metre_count > 10);

	// Shuffled order, small batches
	{
		FieldEvaluator evaluator(rough_field);
		Cached2DCache cache(evaluator, make_params(0.07f, 3, BIG_BUDGET));
		StdVector<unsigned int> order(n);
		// 1009 is prime and does not divide 3000, so this is a permutation
		for (unsigned int i = 0; i < n; ++i) {
			order[i] = (i * 1009u) % n;
		}
		StdVector<float> out(n);
		for (unsigned int begin = 0; begin < n; begin += 7) {
			const unsigned int count = std::min(7u, unsigned(n) - begin);
			float bx[7];
			float bz[7];
			float bo[7];
			for (unsigned int j = 0; j < count; ++j) {
				bx[j] = xs[order[begin + j]];
				bz[j] = zs[order[begin + j]];
			}
			cache.sample(Span<const float>(bx, count), Span<const float>(bz, count), Span<float>(bo, count));
			for (unsigned int j = 0; j < count; ++j) {
				out[order[begin + j]] = bo[j];
			}
		}
		ZN_TEST_ASSERT(same_bits(out, reference));
	}

	// Tiny budget: tiles are evicted and rebuilt all the time
	{
		FieldEvaluator evaluator(rough_field);
		Cached2DCache cache(evaluator, make_params(0.07f, 3, size_t(48) * 1024));
		StdVector<float> out(n);
		for (int pass = 0; pass < 2; ++pass) {
			cache.sample(Span<const float>(xs.data(), n), Span<const float>(zs.data(), n), Span<float>(out.data(), n));
			ZN_TEST_ASSERT(same_bits(out, reference));
		}
	}

	// Threads sharing one cache, each walking the positions from another start
	{
		FieldEvaluator evaluator(rough_field);
		Cached2DCache cache(evaluator, make_params(0.07f, 3, size_t(256) * 1024));
		const unsigned int thread_count = 8;
		StdVector<StdVector<float>> results(thread_count);
		StdVector<std::thread> threads;
		for (unsigned int t = 0; t < thread_count; ++t) {
			results[t].resize(n);
			threads.emplace_back([&, t]() {
				const unsigned int start = (n / thread_count) * t;
				for (unsigned int i = 0; i < n; i += 50) {
					const unsigned int count = std::min(50u, unsigned(n) - i);
					float bx[50];
					float bz[50];
					float bo[50];
					for (unsigned int j = 0; j < count; ++j) {
						bx[j] = xs[(start + i + j) % n];
						bz[j] = zs[(start + i + j) % n];
					}
					cache.sample(Span<const float>(bx, count), Span<const float>(bz, count), Span<float>(bo, count));
					for (unsigned int j = 0; j < count; ++j) {
						results[t][(start + i + j) % n] = bo[j];
					}
				}
			});
		}
		for (std::thread &th : threads) {
			th.join();
		}
		for (unsigned int t = 0; t < thread_count; ++t) {
			ZN_TEST_ASSERT(same_bits(results[t], reference));
		}
	}
}

// Requirements: WRLD-36
void test_cached_2d_cache_memory_is_bounded() {
	const size_t budget = size_t(256) * 1024;
	FieldEvaluator evaluator(rough_field);
	Cached2DCache cache(evaluator, make_params(0.07f, 3, budget));
	// 60 x 60 tiles of rough relief far exceed the budget
	for (int tz = 0; tz < 60; ++tz) {
		StdVector<float> xs;
		StdVector<float> zs;
		for (int tx = 0; tx < 60; ++tx) {
			xs.push_back(8.f * float(tx) + 3.3f);
			zs.push_back(8.f * float(tz) + 4.4f);
		}
		StdVector<float> out(xs.size());
		cache.sample(
				Span<const float>(xs.data(), xs.size()),
				Span<const float>(zs.data(), zs.size()),
				Span<float>(out.data(), out.size())
		);
		ZN_TEST_ASSERT(cache.get_byte_count() <= budget);
	}
	ZN_TEST_ASSERT(cache.get_tile_count() > 0);
	ZN_TEST_ASSERT(cache.get_tile_count() < 3600);
}

// Requirements: WRLD-36
void test_cached_2d_cache_keeps_recently_used_tiles() {
	FieldEvaluator evaluator(plane_field);
	evaluator.watch_tile(0.f, 0.f);
	Cached2DCache cache(evaluator, make_params(0.07f, 3, size_t(64) * 1024));
	const float hot_value = sample_one(cache, 3.5f, 3.5f);
	const uint64_t built = evaluator.get_watched();
	ZN_TEST_ASSERT(built > 0);
	// Many other tiles pass through the cache, the hot tile is used in between
	for (int i = 1; i < 3000; ++i) {
		sample_one(cache, 8.f * float(i % 50) + 3.5f, 8.f * float(i / 50 + 1) + 3.5f);
		ZN_TEST_ASSERT(sample_one(cache, 3.5f, 3.5f) == hot_value);
	}
	ZN_TEST_ASSERT(evaluator.get_watched() == built);
}

// Requirements: WRLD-36
void test_cached_2d_cache_builds_each_tile_once_across_threads() {
	StdVector<float> xs;
	StdVector<float> zs;
	for (int tz = 0; tz < 6; ++tz) {
		for (int tx = 0; tx < 6; ++tx) {
			xs.push_back(8.f * float(tx) + 1.7f);
			zs.push_back(8.f * float(tz) + 5.1f);
		}
	}
	const size_t n = xs.size();

	FieldEvaluator single_evaluator(rough_field);
	{
		Cached2DCache cache(single_evaluator, make_params(0.07f, 3, BIG_BUDGET));
		StdVector<float> out(n);
		cache.sample(Span<const float>(xs.data(), n), Span<const float>(zs.data(), n), Span<float>(out.data(), n));
	}

	FieldEvaluator shared_evaluator(rough_field);
	{
		Cached2DCache cache(shared_evaluator, make_params(0.07f, 3, BIG_BUDGET));
		StdVector<std::thread> threads;
		for (int t = 0; t < 8; ++t) {
			threads.emplace_back([&]() {
				StdVector<float> out(n);
				cache.sample(Span<const float>(xs.data(), n), Span<const float>(zs.data(), n), Span<float>(out.data(), n));
			});
		}
		for (std::thread &th : threads) {
			th.join();
		}
	}
	ZN_TEST_ASSERT(single_evaluator.get_total() > 0);
	ZN_TEST_ASSERT(shared_evaluator.get_total() == single_evaluator.get_total());
}

// Requirements: WRLD-36
void test_cached_2d_cache_smooth_tiles_are_cheap() {
	FieldEvaluator evaluator(plane_field);
	Cached2DCache cache(evaluator, make_params(0.07f, 3, BIG_BUDGET));
	StdVector<float> xs;
	StdVector<float> zs;
	for (int tz = 0; tz < 8; ++tz) {
		for (int tx = 0; tx < 8; ++tx) {
			xs.push_back(8.f * float(tx) + 2.f);
			zs.push_back(8.f * float(tz) + 2.f);
		}
	}
	StdVector<float> out(xs.size());
	cache.sample(
			Span<const float>(xs.data(), xs.size()), Span<const float>(zs.data(), xs.size()), Span<float>(out.data(), out.size())
	);
	// 8 x 8 tiles plus a ring of neighbours: the coarse lattice, the midpoints of the first refinement and the centres of the second
	ZN_TEST_ASSERT(evaluator.get_total() >= uint64_t(8 * 8 * 81));
	ZN_TEST_ASSERT(evaluator.get_total() <= uint64_t(10 * 10 * 600));
}

// Requirements: WRLD-36
void test_cached_2d_cache_range_is_sound() {
	FieldEvaluator evaluator(rough_field);
	Cached2DCache cache(evaluator, make_params(0.07f, 3, BIG_BUDGET));
	const math::Interval boxes_x[] = { math::Interval(-20.f, 20.f), math::Interval(10.f, 11.f), math::Interval(16.f, 24.f) };
	const math::Interval boxes_z[] = { math::Interval(-20.f, 20.f), math::Interval(0.f, 1.f), math::Interval(0.f, 8.f) };
	for (unsigned int b = 0; b < 3; ++b) {
		math::Interval range;
		ZN_TEST_ASSERT(cache.try_get_range(boxes_x[b], boxes_z[b], range));
		for (int iz = 0; iz <= 80; ++iz) {
			for (int ix = 0; ix <= 80; ++ix) {
				const float x = boxes_x[b].min + (boxes_x[b].max - boxes_x[b].min) * float(ix) / 80.f;
				const float z = boxes_z[b].min + (boxes_z[b].max - boxes_z[b].min) * float(iz) / 80.f;
				ZN_TEST_ASSERT(range.contains(sample_one(cache, x, z)));
			}
		}
	}
	// More tiles than the cap: refused
	math::Interval big;
	ZN_TEST_ASSERT(!cache.try_get_range(math::Interval(0.f, 1000.f), math::Interval(0.f, 1000.f), big));
	// Not finite: refused
	ZN_TEST_ASSERT(!cache.try_get_range(math::Interval(0.f, INFINITY), math::Interval(0.f, 1.f), big));
}

// Requirements: WRLD-36
void test_cached_2d_cache_range_rejects_non_finite_values() {
	// Control: with finite values the same box has a range
	{
		FieldEvaluator evaluator(plane_field);
		Cached2DCache cache(evaluator, make_params(0.07f, 3, BIG_BUDGET));
		math::Interval range;
		ZN_TEST_ASSERT(cache.try_get_range(math::Interval(0.f, 4.f), math::Interval(0.f, 4.f), range));
	}
	const float bad_values[] = { NAN, INFINITY, -INFINITY };
	for (float bad : bad_values) {
		FieldEvaluator evaluator([bad](float x, float z) { return x > 0.5f ? bad : plane_field(x, z); });
		Cached2DCache cache(evaluator, make_params(0.07f, 3, BIG_BUDGET));
		math::Interval range;
		ZN_TEST_ASSERT(!cache.try_get_range(math::Interval(0.f, 4.f), math::Interval(0.f, 4.f), range));
	}
}

// Requirements: WRLD-36
void test_cached_2d_cache_non_finite_inputs() {
	FieldEvaluator evaluator(plane_field);
	Cached2DCache cache(evaluator, make_params(0.07f, 3, BIG_BUDGET));
	const float bad[] = { NAN, INFINITY, -INFINITY, 1e30f, -1e30f };
	for (float v : bad) {
		ZN_TEST_ASSERT(std::isfinite(sample_one(cache, v, 1.f)));
		ZN_TEST_ASSERT(std::isfinite(sample_one(cache, 1.f, v)));
	}
	ZN_TEST_ASSERT(sample_one(cache, NAN, 1.f) == sample_one(cache, -Cached2DCache::COORDINATE_LIMIT, 1.f));
	ZN_TEST_ASSERT(sample_one(cache, -Cached2DCache::COORDINATE_LIMIT, 1.f) == plane_field(-Cached2DCache::COORDINATE_LIMIT, 1.f));
	ZN_TEST_ASSERT(sample_one(cache, 1e30f, 1.f) == plane_field(Cached2DCache::COORDINATE_LIMIT, 1.f));
}

// Requirements: WRLD-36
void test_cached_2d_cache_rejects_invalid_parameters() {
	typedef Cached2DCache C;
	ZN_TEST_ASSERT(C::validate_params(0.07f, 4, 256, 1).empty());
	ZN_TEST_ASSERT(C::validate_params(0.07f, 0, 4, 0).empty());
	ZN_TEST_ASSERT(!C::validate_params(0.f, 3, 256, 1).empty());
	ZN_TEST_ASSERT(!C::validate_params(-1.f, 3, 256, 1).empty());
	ZN_TEST_ASSERT(!C::validate_params(NAN, 3, 256, 1).empty());
	ZN_TEST_ASSERT(!C::validate_params(INFINITY, 3, 256, 1).empty());
	ZN_TEST_ASSERT(!C::validate_params(0.07f, -1, 256, 1).empty());
	ZN_TEST_ASSERT(!C::validate_params(0.07f, 5, 256, 1).empty());
	ZN_TEST_ASSERT(!C::validate_params(0.07f, 3, 3, 1).empty());
	ZN_TEST_ASSERT(!C::validate_params(0.07f, 3, 65537, 1).empty());
	ZN_TEST_ASSERT(!C::validate_params(0.07f, 3, 256, -1).empty());
	ZN_TEST_ASSERT(!C::validate_params(0.07f, 3, 256, 9).empty());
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
		float tolerance,
		int max_cached_lod,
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
	g->set_node_param(out_cached_node, 1, tolerance);
	g->set_node_param(out_cached_node, 4, max_cached_lod);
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
void test_cached_2d_node_exact_at_whole_metres() {
	uint32_t z_factor_node;
	Ref<VoxelGraphFunction> inner = make_quadratic_function(3.f, z_factor_node);
	uint32_t cached_node;
	Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, 0.07f, 1, cached_node);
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
void test_cached_2d_node_stays_within_tolerance() {
	const float tolerance = 0.07f;
	uint32_t z_factor_node;
	Ref<VoxelGraphFunction> inner = make_quadratic_function(3.f, z_factor_node);
	uint32_t cached_node;
	Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, tolerance, 1, cached_node);
	ZN_TEST_ASSERT(generator->compile(true).success);

	// f = x^2 + 3z: gradient (2x, 3)
	for (int iz = 0; iz < 60; ++iz) {
		for (int ix = 0; ix < 60; ++ix) {
			const float x = -3.f + 0.1337f * float(ix);
			const float z = -3.f + 0.1291f * float(iz);
			const float exact = x * x + 3.f * z;
			const float gx = 2.f * x;
			const float surface_error = std::abs(sample_generator(**generator, x, z) - exact) / std::sqrt(1.f + gx * gx + 9.f);
			ZN_TEST_ASSERT(surface_error <= 1.25f * tolerance);
		}
	}
}

namespace {

// Main graph with Cached2D fed by (x + 0.37, z + 0.61), so voxel positions are never lattice nodes
Ref<VoxelGeneratorGraph> make_offset_generator(Ref<VoxelGraphFunction> inner, bool cached, int max_cached_lod) {
	Ref<VoxelGeneratorGraph> generator;
	generator.instantiate();
	generator->set_sdf_clip_threshold(1.0e9f);
	Ref<VoxelGraphFunction> g = generator->get_main_function();
	const uint32_t n_x = g->create_node(VoxelGraphFunction::NODE_INPUT_X, Vector2());
	const uint32_t n_z = g->create_node(VoxelGraphFunction::NODE_INPUT_Z, Vector2());
	const uint32_t n_ax = g->create_node(VoxelGraphFunction::NODE_ADD, Vector2());
	const uint32_t n_az = g->create_node(VoxelGraphFunction::NODE_ADD, Vector2());
	const uint32_t n_fn = g->create_node(cached ? VoxelGraphFunction::NODE_CACHED_2D : VoxelGraphFunction::NODE_FUNCTION, Vector2());
	const uint32_t n_out = g->create_node(VoxelGraphFunction::NODE_OUTPUT_SDF, Vector2());
	g->set_node_default_input(n_ax, 1, 0.37f);
	g->set_node_default_input(n_az, 1, 0.61f);
	g->add_connection(n_x, 0, n_ax, 0);
	g->add_connection(n_z, 0, n_az, 0);
	g->set_node_param(n_fn, 0, inner);
	if (cached) {
		g->set_node_param(n_fn, 4, max_cached_lod);
	}
	g->add_connection(n_ax, 0, n_fn, 0);
	g->add_connection(n_az, 0, n_fn, 1);
	g->add_connection(n_fn, 0, n_out, 0);
	return generator;
}

void generate_flat_block(VoxelGeneratorGraph &generator, Vector3i origin, int lod, VoxelBuffer &buffer) {
	buffer.create(16, 16, 16);
	buffer.set_channel_depth(VoxelBuffer::CHANNEL_SDF, VoxelBuffer::DEPTH_32_BIT);
	generator.generate_block(VoxelGenerator::VoxelQueryData{ buffer, origin, uint32_t(lod) });
}

} // namespace

// Requirements: WRLD-36
void test_cached_2d_node_uses_the_cache_only_up_to_max_cached_lod() {
	uint32_t z_factor_node;
	Ref<VoxelGraphFunction> inner = make_quadratic_function(3.f, z_factor_node);
	Ref<VoxelGeneratorGraph> cached = make_offset_generator(inner, true, 1);
	Ref<VoxelGeneratorGraph> exact = make_offset_generator(inner, false, 0);
	ZN_TEST_ASSERT(cached->compile(true).success);
	ZN_TEST_ASSERT(exact->compile(true).success);

	const Vector3i origin(-40, 0, 24);
	bool cache_differs_from_exact = false;
	for (int lod = 0; lod <= 3; ++lod) {
		VoxelBuffer cached_block(VoxelBuffer::ALLOCATOR_DEFAULT);
		VoxelBuffer exact_block(VoxelBuffer::ALLOCATOR_DEFAULT);
		generate_flat_block(**cached, origin, lod, cached_block);
		generate_flat_block(**exact, origin, lod, exact_block);
		for (int z = 0; z < 16; ++z) {
			for (int x = 0; x < 16; ++x) {
				const float c = cached_block.get_voxel_f(x, 0, z, VoxelBuffer::CHANNEL_SDF);
				const float e = exact_block.get_voxel_f(x, 0, z, VoxelBuffer::CHANNEL_SDF);
				if (lod <= 1) {
					// Cached: same values as the series path, which always runs at LOD 0
					const float px = float(origin.x + (x << lod));
					const float pz = float(origin.z + (z << lod));
					ZN_TEST_ASSERT(c == sample_generator(**cached, px, pz));
					cache_differs_from_exact = cache_differs_from_exact || std::abs(c - e) > 1e-4f;
				} else {
					// Beyond max_cached_lod: the function itself
					ZN_TEST_ASSERT(std::abs(c - e) <= 1e-5f * (1.f + std::abs(e)));
				}
			}
		}
	}
	ZN_TEST_ASSERT(cache_differs_from_exact);
}

// Requirements: WRLD-36
void test_cached_2d_node_max_cached_lod_zero_and_eight() {
	uint32_t z_factor_node;
	Ref<VoxelGraphFunction> inner = make_quadratic_function(3.f, z_factor_node);
	// max_cached_lod 0: LOD 1 is already exact
	{
		Ref<VoxelGeneratorGraph> cached = make_offset_generator(inner, true, 0);
		Ref<VoxelGeneratorGraph> exact = make_offset_generator(inner, false, 0);
		ZN_TEST_ASSERT(cached->compile(true).success);
		ZN_TEST_ASSERT(exact->compile(true).success);
		VoxelBuffer a(VoxelBuffer::ALLOCATOR_DEFAULT);
		VoxelBuffer b(VoxelBuffer::ALLOCATOR_DEFAULT);
		generate_flat_block(**cached, Vector3i(-40, 0, 24), 1, a);
		generate_flat_block(**exact, Vector3i(-40, 0, 24), 1, b);
		for (int z = 0; z < 16; ++z) {
			for (int x = 0; x < 16; ++x) {
				const float c = a.get_voxel_f(x, 0, z, VoxelBuffer::CHANNEL_SDF);
				const float e = b.get_voxel_f(x, 0, z, VoxelBuffer::CHANNEL_SDF);
				ZN_TEST_ASSERT(std::abs(c - e) <= 1e-5f * (1.f + std::abs(e)));
			}
		}
	}
	// max_cached_lod 8: LOD 3 still goes through the cache
	{
		Ref<VoxelGeneratorGraph> cached = make_offset_generator(inner, true, 8);
		ZN_TEST_ASSERT(cached->compile(true).success);
		VoxelBuffer a(VoxelBuffer::ALLOCATOR_DEFAULT);
		generate_flat_block(**cached, Vector3i(-40, 0, 24), 3, a);
		for (int z = 0; z < 16; ++z) {
			for (int x = 0; x < 16; ++x) {
				const float px = float(-40 + (x << 3));
				const float pz = float(24 + (z << 3));
				ZN_TEST_ASSERT(a.get_voxel_f(x, 0, z, VoxelBuffer::CHANNEL_SDF) == sample_generator(**cached, px, pz));
			}
		}
	}
}

// Requirements: WRLD-36
void test_voxel_graph_lod_hook_keeps_results_without_cached_2d() {
	// SDF = 0.05 * x + z - y, no Cached2D node
	Ref<VoxelGeneratorGraph> generator;
	generator.instantiate();
	generator->set_sdf_clip_threshold(1.0e9f);
	Ref<VoxelGraphFunction> g = generator->get_main_function();
	const uint32_t n_x = g->create_node(VoxelGraphFunction::NODE_INPUT_X, Vector2());
	const uint32_t n_y = g->create_node(VoxelGraphFunction::NODE_INPUT_Y, Vector2());
	const uint32_t n_z = g->create_node(VoxelGraphFunction::NODE_INPUT_Z, Vector2());
	const uint32_t n_mul = g->create_node(VoxelGraphFunction::NODE_MULTIPLY, Vector2());
	const uint32_t n_add = g->create_node(VoxelGraphFunction::NODE_ADD, Vector2());
	const uint32_t n_sub = g->create_node(VoxelGraphFunction::NODE_SUBTRACT, Vector2());
	const uint32_t n_out = g->create_node(VoxelGraphFunction::NODE_OUTPUT_SDF, Vector2());
	g->set_node_default_input(n_mul, 1, 0.05f);
	g->add_connection(n_x, 0, n_mul, 0);
	g->add_connection(n_mul, 0, n_add, 0);
	g->add_connection(n_z, 0, n_add, 1);
	g->add_connection(n_add, 0, n_sub, 0);
	g->add_connection(n_y, 0, n_sub, 1);
	g->add_connection(n_sub, 0, n_out, 0);
	ZN_TEST_ASSERT(generator->compile(true).success);

	const Vector3i origin(-40, 8, 24);
	for (int lod = 0; lod <= 4; ++lod) {
		VoxelBuffer block(VoxelBuffer::ALLOCATOR_DEFAULT);
		generate_flat_block(**generator, origin, lod, block);
		for (int y = 0; y < 16; ++y) {
			for (int z = 0; z < 16; ++z) {
				for (int x = 0; x < 16; ++x) {
					const float px = float(origin.x + (x << lod));
					const float py = float(origin.y + (y << lod));
					const float pz = float(origin.z + (z << lod));
					const float expected = 0.05f * px + pz - py;
					ZN_TEST_ASSERT(std::abs(block.get_voxel_f(x, y, z, VoxelBuffer::CHANNEL_SDF) - expected) <= 1e-5f);
				}
			}
		}
	}
}

// Requirements: WRLD-36
void test_cached_2d_node_range_is_sound_at_every_lod() {
	uint32_t z_factor_node;
	Ref<VoxelGraphFunction> inner = make_quadratic_function(3.f, z_factor_node);
	Ref<VoxelGeneratorGraph> cached = make_offset_generator(inner, true, 1);
	// Default clip threshold: blocks entirely beyond it are filled uniformly, using the range analysis
	cached->set_sdf_clip_threshold(1.5f);
	ZN_TEST_ASSERT(cached->compile(true).success);
	Ref<VoxelGeneratorGraph> exact = make_offset_generator(inner, false, 0);
	exact->set_sdf_clip_threshold(1.5f);
	ZN_TEST_ASSERT(exact->compile(true).success);

	// Away from the origin the function is far from 0, so most blocks are uniform: both generators must agree on that
	const Vector3i origins[] = { Vector3i(-40, 0, 24), Vector3i(100, 0, -300), Vector3i(0, 0, 0) };
	for (const Vector3i &origin : origins) {
		for (int lod = 0; lod <= 3; ++lod) {
			VoxelBuffer a(VoxelBuffer::ALLOCATOR_DEFAULT);
			VoxelBuffer b(VoxelBuffer::ALLOCATOR_DEFAULT);
			a.create(16, 16, 16);
			b.create(16, 16, 16);
			a.set_channel_depth(VoxelBuffer::CHANNEL_SDF, VoxelBuffer::DEPTH_32_BIT);
			b.set_channel_depth(VoxelBuffer::CHANNEL_SDF, VoxelBuffer::DEPTH_32_BIT);
			cached->generate_block(VoxelGenerator::VoxelQueryData{ a, origin, uint32_t(lod) });
			exact->generate_block(VoxelGenerator::VoxelQueryData{ b, origin, uint32_t(lod) });
			// Both agree on which side of the clip threshold each voxel is (the cache error is far below 1.5)
			for (int z = 0; z < 16; ++z) {
				for (int x = 0; x < 16; ++x) {
					const float c = a.get_voxel_f(x, 0, z, VoxelBuffer::CHANNEL_SDF);
					const float e = b.get_voxel_f(x, 0, z, VoxelBuffer::CHANNEL_SDF);
					ZN_TEST_ASSERT(std::abs(e) > 1.5f ? std::abs(c) > 1.5f - 0.2f : std::abs(c - e) < 0.2f);
				}
			}
		}
	}
}

// Requirements: WRLD-36
void test_cached_2d_node_rejects_invalid_setup() {
	uint32_t z_factor_node;
	uint32_t cached_node;
	const char *const shape_message = "must have inputs [InputX, InputZ] and exactly one output";

	// Null function: the generic compiler rejects null object parameters before compile_func runs
	{
		Ref<VoxelGeneratorGraph> generator = make_cached_generator(Ref<VoxelGraphFunction>(), 0.07f, 1, cached_node);
		check_compile_error(**generator, cached_node, "does not inherit Resource");
	}
	// Tolerance must be finite and above 0
	{
		const float bad[] = { 0.f, -0.5f, NAN, INFINITY };
		for (float tolerance : bad) {
			Ref<VoxelGraphFunction> inner = make_quadratic_function(3.f, z_factor_node);
			Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, tolerance, 1, cached_node);
			check_compile_error(**generator, cached_node, "tolerance must be a finite number above 0");
		}
	}
	// Level, memory and LOD limits
	{
		struct Case {
			uint32_t param;
			int value;
			const char *message;
		};
		const Case cases[] = {
			{ 2, 5, "max_level must be between 0 and 4" },
			{ 2, -1, "max_level must be between 0 and 4" },
			{ 3, 3, "max_memory_mib must be between 4 and 65536" },
			{ 3, 70000, "max_memory_mib must be between 4 and 65536" },
			{ 4, -1, "max_cached_lod must be between 0 and 8" },
			{ 4, 9, "max_cached_lod must be between 0 and 8" },
		};
		for (const Case &c : cases) {
			Ref<VoxelGraphFunction> inner = make_quadratic_function(3.f, z_factor_node);
			Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, 0.07f, 1, cached_node);
			generator->get_main_function()->set_node_param(cached_node, c.param, c.value);
			check_compile_error(**generator, cached_node, c.message);
		}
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
		Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, 0.07f, 1, cached_node);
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
		Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, 0.07f, 1, cached_node);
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
		Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, 0.07f, 1, cached_node);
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
		Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, 0.07f, 1, cached_node);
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
		inner->set_node_param(n_c, 1, 0.07f);
		inner->add_connection(n_x, 0, n_c, 0);
		inner->add_connection(n_z, 0, n_c, 1);
		inner->add_connection(n_c, 0, n_out, 0);
		inner->auto_pick_inputs_and_outputs();
		Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, 0.07f, 1, cached_node);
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
	Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, 0.07f, 1, cached_node);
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
	Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, 0.07f, 1, cached_node);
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
	Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, 0.07f, 1, cached_node);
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
	Ref<VoxelGeneratorGraph> generator = make_cached_generator(inner, 0.07f, 1, cached_node);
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
	g->set_node_param(n_c1, 1, 0.07f);
	g->set_node_param(n_c2, 0, constant);
	g->set_node_param(n_c2, 1, 0.07f);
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
		const float expected = p[0] * p[0] + 3.f * p[1] + 2.5f;
		ZN_TEST_ASSERT(std::abs(sample_generator(**generator, p[0], p[1]) - expected) < 1e-5f);
	}
}

// Requirements: WRLD-36
void test_cached_2d_node_block_order_independent() {
	const float tolerance = 0.07f;
	uint32_t z_factor_node_a;
	uint32_t z_factor_node_b;
	Ref<VoxelGraphFunction> inner_a = make_quadratic_function(3.f, z_factor_node_a);
	Ref<VoxelGraphFunction> inner_b = make_quadratic_function(3.f, z_factor_node_b);
	uint32_t cached_a;
	uint32_t cached_b;
	Ref<VoxelGeneratorGraph> forward = make_cached_generator(inner_a, tolerance, 1, cached_a);
	Ref<VoxelGeneratorGraph> reversed = make_cached_generator(inner_b, tolerance, 1, cached_b);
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
	Ref<VoxelGeneratorGraph> cached_generator = make_cached_generator(inner, 0.07f, 1, cached_node);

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
	wrapper->set_node_param(w_cached, 1, 0.07f);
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
