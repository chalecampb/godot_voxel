#ifndef VOXEL_GRAPH_CACHED_2D_CACHE_H
#define VOXEL_GRAPH_CACHED_2D_CACHE_H

#include "../../util/containers/span.h"
#include "../../util/containers/std_unordered_map.h"
#include "../../util/containers/std_vector.h"
#include "../../util/math/interval.h"
#include "../../util/string/std_string.h"
#include "../../util/thread/mutex.h"
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>

namespace zylann::voxel::pg {

// Lazily filled, thread-shared cache of a smooth 2D function, used by the Cached2D graph node.
//
// The plane is cut into world-aligned square tiles of TILE_SIZE metres. Each tile stores the function sampled on a
// lattice whose spacing is chosen per tile among 1, 1/2, 1/4, 1/8 and 1/16 metre (levels 0..4), as coarse as the function
// allows while the interpolated surface stays within `tolerance` of it. Values between nodes are bilinear.
//
// Everything a lookup returns is a pure function of the evaluated function, the parameters and the position. It does not
// depend on cache contents, eviction, threads or the order of queries.
class Cached2DCache {
public:
	static constexpr int TILE_SIZE = 4;
	static constexpr int MAX_LEVEL_LIMIT = 4;
	static constexpr int SHARDS = 16;
	// Range queries over more tiles than this are refused, so the caller analyses the function instead.
	static constexpr int MAX_RANGE_TILES = 256;
	// Lookup coordinates are clamped to this magnitude. It also maps NaN to a finite value.
	static constexpr float COORDINATE_LIMIT = 8388608.f;

	struct Params {
		// Allowed surface error, in metres: |height difference| / sqrt(1 + slope^2).
		float tolerance = 0.07f;
		// Finest level allowed. Level k has a lattice spacing of 1 / 2^k metres.
		int max_level = 4;
		// Upper bound of the memory held by tiles.
		size_t max_bytes = size_t(256) * 1024 * 1024;
	};

	// Computes the function at positions. Must be thread-safe, and must give each position the same result whatever
	// the batch it is in.
	class Evaluator {
	public:
		virtual ~Evaluator() {}
		virtual void evaluate(Span<const float> x, Span<const float> z, Span<float> out) const = 0;
	};

	struct Stats {
		// Counters of the whole process, shared by every cache. They exist for measurement and tests.
		uint64_t live_bytes = 0;
		uint64_t peak_bytes = 0;
		uint64_t tiles_built = 0;
		uint64_t node_evaluations = 0;
		uint64_t tiles_per_level[MAX_LEVEL_LIMIT + 1] = {};
		uint64_t second_stage_runs[MAX_LEVEL_LIMIT + 1] = {};
		uint64_t second_stage_skips[MAX_LEVEL_LIMIT + 1] = {};
		uint64_t sparse_accepts = 0;
		uint64_t sparse_escalations = 0;
	};

	// Tuning experiments (measurement only)
	enum Tuning { TUNE_REUSE_CENTRES = 1, TUNE_ADAPTIVE_SECOND_STAGE = 2, TUNE_SPARSE_LEVEL_0 = 4, TUNE_STRIPED_FINEST_SECOND_STAGE = 8, TUNE_SPARSE_ALL_LEVELS = 16 };
	static void set_tuning(int flags);

	// Returns an empty string if the parameters are valid, otherwise a message naming the problem.
	static StdString validate_params(float tolerance, int64_t max_level, int64_t max_memory_mib, int64_t max_cached_lod);

	Cached2DCache(const Evaluator &evaluator, const Params &params);
	~Cached2DCache();

	// out[i] = value of the function at (x[i], z[i]). Thread-safe.
	void sample(Span<const float> x, Span<const float> z, Span<float> out) const;

	// Finds the range of values over the box. Returns false if the box covers too many tiles or any covered node is not
	// finite. Thread-safe.
	bool try_get_range(math::Interval x, math::Interval z, math::Interval &out) const;

	// Lattice level of the tile containing the position. Introspection for tests.
	int get_level_at(float x, float z) const;

	// Number of tiles held now (stitched tiles only), and bytes they use. Introspection for tests.
	unsigned int get_tile_count() const;
	size_t get_byte_count() const;

	static Stats get_global_stats();
	static void reset_global_peak();

private:
	struct Tile;
	struct Slot;
	struct Shard;

	std::shared_ptr<const Tile> get_tile(bool stitched, int32_t tx, int32_t tz) const;
	std::shared_ptr<const Tile> build_raw_tile(int32_t tx, int32_t tz) const;
	std::shared_ptr<const Tile> build_stitched_tile(int32_t tx, int32_t tz) const;
	void evict(Shard &shard, bool stitched) const;

	const Evaluator &_evaluator;
	const Params _params;
	size_t _shard_budget_stitched;
	size_t _shard_budget_raw;
	Shard *_shards;
};

} // namespace zylann::voxel::pg

#endif // VOXEL_GRAPH_CACHED_2D_CACHE_H
