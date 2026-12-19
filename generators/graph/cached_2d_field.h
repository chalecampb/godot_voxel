#ifndef VOXEL_GRAPH_CACHED_2D_FIELD_H
#define VOXEL_GRAPH_CACHED_2D_FIELD_H

#include "../../util/containers/span.h"
#include "../../util/containers/std_unordered_map.h"
#include "../../util/containers/std_vector.h"
#include "../../util/errors.h"
#include "../../util/math/funcs.h"
#include "../../util/math/interval.h"
#include "../../util/thread/mutex.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <utility>

namespace zylann::voxel::pg {

// Lazily filled cache of a 2D function sampled on a lattice of spacing `s`, with bilinear interpolation between nodes.
// Node (i, k) holds f(i * s, k * s). Nodes are stored in tiles of 8 x 8 and evaluated only when first requested.
// Values depend only on the lattice and the function, never on batch size, order, threads or eviction.
class Cached2DField {
public:
	static constexpr int TILE_CELLS = 8;
	static constexpr int SHARDS = 16;
	static constexpr size_t MAX_RANGE_NODES = 4096;
	static constexpr size_t EVAL_BATCH = 1024;
	// Lattice coordinates are clamped to this magnitude. It also maps NaN and infinite inputs to finite nodes.
	static constexpr float LATTICE_LIMIT = 8388608.f;

	Cached2DField(float spacing, unsigned int max_tiles) : _spacing(spacing), _max_tiles(max_tiles) {
		_shard_capacity = std::max(1u, (max_tiles + SHARDS - 1) / SHARDS);
	}

	// Evaluates the field at each (x[i], z[i]) into out[i].
	// `eval(Span<const float> x, Span<const float> z, Span<float> out)` computes f at nodes. It must be thread-safe.
	template <typename F>
	void sample(Span<const float> x, Span<const float> z, Span<float> out, const F &eval) {
		ZN_ASSERT(x.size() == z.size());
		ZN_ASSERT(x.size() == out.size());
		thread_local StdVector<uint64_t> keys;
		thread_local StdVector<float> values;

		// Collect the nodes interpolation needs. Consecutive duplicates are skipped, which removes most of them
		// for samples swept in order, so the sort below works on far fewer keys.
		keys.clear();
		for (size_t j = 0; j < x.size(); ++j) {
			const Axis ax = make_axis(x[j]);
			const Axis az = make_axis(z[j]);
			push_unique_back(keys, make_node_key(ax.index, az.index));
			if (ax.weight > 0.f) {
				push_unique_back(keys, make_node_key(ax.index + 1, az.index));
			}
			if (az.weight > 0.f) {
				push_unique_back(keys, make_node_key(ax.index, az.index + 1));
				if (ax.weight > 0.f) {
					push_unique_back(keys, make_node_key(ax.index + 1, az.index + 1));
				}
			}
		}
		std::sort(keys.begin(), keys.end());
		keys.erase(std::unique(keys.begin(), keys.end()), keys.end());

		values.resize(keys.size());
		fetch_nodes(Span<const uint64_t>(keys.data(), keys.size()), Span<float>(values.data(), values.size()), eval);

		// Consecutive samples usually read nodes next to the previous lookup, so the cursor starts from its last hit
		NodeCursor cursor{ keys.data(), keys.size(), 0 };
		for (size_t j = 0; j < x.size(); ++j) {
			const Axis ax = make_axis(x[j]);
			const Axis az = make_axis(z[j]);
			const float a_lo = cursor.value(values, ax.index, az.index);
			float a = a_lo;
			if (ax.weight > 0.f) {
				a = lerp(a_lo, cursor.value(values, ax.index + 1, az.index), ax.weight);
			}
			float v = a;
			if (az.weight > 0.f) {
				float b = cursor.value(values, ax.index, az.index + 1);
				if (ax.weight > 0.f) {
					b = lerp(b, cursor.value(values, ax.index + 1, az.index + 1), ax.weight);
				}
				v = lerp(a, b, az.weight);
			}
			out[j] = v;
		}
	}

	// Gets the min and max of the nodes covering the box [x] x [z], widened by a small tolerance.
	// Returns false if the box needs more than MAX_RANGE_NODES nodes or has non-finite bounds.
	template <typename F>
	bool try_get_node_range(math::Interval x, math::Interval z, math::Interval &out, const F &eval) {
		if (!std::isfinite(x.min) || !std::isfinite(x.max) || !std::isfinite(z.min) || !std::isfinite(z.max)) {
			return false;
		}
		const Bounds bx = node_bounds(x);
		const Bounds bz = node_bounds(z);
		const int64_t count = int64_t(bx.hi - bx.lo + 1) * int64_t(bz.hi - bz.lo + 1);
		if (count > int64_t(MAX_RANGE_NODES)) {
			return false;
		}

		thread_local StdVector<uint64_t> keys;
		thread_local StdVector<float> values;
		keys.clear();
		for (int32_t k = bz.lo; k <= bz.hi; ++k) {
			for (int32_t i = bx.lo; i <= bx.hi; ++i) {
				keys.push_back(make_node_key(i, k));
			}
		}
		std::sort(keys.begin(), keys.end());
		keys.erase(std::unique(keys.begin(), keys.end()), keys.end());

		values.resize(keys.size());
		fetch_nodes(Span<const uint64_t>(keys.data(), keys.size()), Span<float>(values.data(), values.size()), eval);

		// A non-finite node would poison min/max or make the widened bounds invalid, so the caller must analyse instead
		float min_v = values[0];
		float max_v = values[0];
		for (float v : values) {
			if (!std::isfinite(v)) {
				return false;
			}
			min_v = std::min(min_v, v);
			max_v = std::max(max_v, v);
		}
		const float eps = 1e-6f * std::max(std::abs(min_v), std::abs(max_v)) + 1e-6f;
		const float lo = min_v - eps;
		const float hi = max_v + eps;
		if (!std::isfinite(lo) || !std::isfinite(hi)) {
			return false;
		}
		out = math::Interval(lo, hi);
		return true;
	}

	// Interval covering every node that can influence values in `v`: [floor(min / s) * s, (floor(max / s) + 1) * s]
	math::Interval expand_to_nodes(math::Interval v) const {
		const Bounds b = node_bounds(v);
		return math::Interval(float(b.lo) * _spacing, float(b.hi) * _spacing);
	}

	unsigned int get_tile_count() const {
		unsigned int count = 0;
		for (const Shard &shard : _shards) {
			MutexLock lock(shard.mutex);
			count += shard.tiles.size();
		}
		return count;
	}

	uint64_t get_evaluated_node_count() const {
		return _evaluated_node_count.load();
	}

	float get_spacing() const {
		return _spacing;
	}

private:
	static constexpr uint64_t TILE_OFFSET = uint64_t(1) << 21;
	static constexpr uint64_t TILE_MASK = (uint64_t(1) << 22) - 1;

	struct Axis {
		int32_t index;
		float weight;
	};

	struct Bounds {
		int32_t lo;
		int32_t hi;
	};

	struct Tile {
		float values[TILE_CELLS * TILE_CELLS];
		uint64_t valid = 0;
		uint64_t last_use = 0;
	};

	struct Shard {
		mutable Mutex mutex;
		StdUnorderedMap<uint64_t, Tile> tiles;
		uint64_t tick = 0;
	};

	static void push_unique_back(StdVector<uint64_t> &keys, uint64_t key) {
		if (keys.empty() || keys.back() != key) {
			keys.push_back(key);
		}
	}

	// Lookup over a sorted unique key list. Keeps a hint so that nearby keys avoid a binary search.
	struct NodeCursor {
		const uint64_t *keys;
		size_t count;
		size_t hint;

		float value(const StdVector<float> &values, int32_t i, int32_t k) {
			const uint64_t key = make_node_key(i, k);
			if (hint < count && keys[hint] == key) {
				return values[hint];
			}
			if (hint + 1 < count && keys[hint + 1] == key) {
				++hint;
				return values[hint];
			}
			const uint64_t *it = std::lower_bound(keys, keys + count, key);
			ZN_ASSERT(it != keys + count && *it == key);
			hint = size_t(it - keys);
			return values[hint];
		}
	};

	static float lerp(float a, float b, float t) {
		return a * (1.f - t) + b * t;
	}

	static float clamp_lattice(float c) {
		if (!(c >= -LATTICE_LIMIT)) {
			c = -LATTICE_LIMIT;
		}
		if (c > LATTICE_LIMIT) {
			c = LATTICE_LIMIT;
		}
		return c;
	}

	Axis make_axis(float v) const {
		const float c = clamp_lattice(v / _spacing);
		const float fl = std::floor(c);
		return Axis{ int32_t(fl), c - fl };
	}

	Bounds node_bounds(math::Interval v) const {
		const float c0 = clamp_lattice(v.min / _spacing);
		const float c1 = clamp_lattice(v.max / _spacing);
		return Bounds{ int32_t(std::floor(c0)), int32_t(std::floor(c1)) + 1 };
	}

	// Packs tile and in-tile position into one key. Sorting keys groups nodes by tile.
	static uint64_t make_node_key(int32_t i, int32_t k) {
		const int32_t tx = math::floordiv(i, TILE_CELLS);
		const int32_t tz = math::floordiv(k, TILE_CELLS);
		const uint64_t local = uint64_t(i - tx * TILE_CELLS) * TILE_CELLS + uint64_t(k - tz * TILE_CELLS);
		const uint64_t ux = uint64_t(int64_t(tx) + int64_t(TILE_OFFSET));
		const uint64_t uz = uint64_t(int64_t(tz) + int64_t(TILE_OFFSET));
		return (ux << 28) | (uz << 6) | local;
	}

	static uint64_t tile_key_of(uint64_t key) {
		return ((key >> 28) << 32) | ((key >> 6) & TILE_MASK);
	}

	static uint32_t shard_index_of(uint64_t tile_key) {
		const uint32_t tx = uint32_t(tile_key >> 32);
		const uint32_t tz = uint32_t(tile_key & 0xffffffffu);
		return ((tx * 73856093u) ^ (tz * 19349663u)) % SHARDS;
	}

	static float node_value(
			const StdVector<uint64_t> &keys,
			const StdVector<float> &values,
			int32_t i,
			int32_t k
	) {
		const uint64_t key = make_node_key(i, k);
		const auto it = std::lower_bound(keys.begin(), keys.end(), key);
		ZN_ASSERT(it != keys.end() && *it == key);
		return values[size_t(it - keys.begin())];
	}

	// Evaluates the nodes of a sorted list of unique keys, reading the cache where possible.
	// Missing nodes are evaluated with no lock held, then written back into the cache.
	template <typename F>
	void fetch_nodes(Span<const uint64_t> keys, Span<float> values, const F &eval) {
		thread_local StdVector<uint32_t> missing;
		thread_local StdVector<float> xs;
		thread_local StdVector<float> zs;
		thread_local StdVector<float> out;
		missing.clear();

		// Read the cache, one shard lock per run of nodes in the same tile
		size_t begin = 0;
		while (begin < keys.size()) {
			const uint64_t tile_key = tile_key_of(keys[begin]);
			size_t end = begin + 1;
			while (end < keys.size() && tile_key_of(keys[end]) == tile_key) {
				++end;
			}
			Shard &shard = _shards[shard_index_of(tile_key)];
			MutexLock lock(shard.mutex);
			++shard.tick;
			const auto it = shard.tiles.find(tile_key);
			if (it != shard.tiles.end()) {
				it->second.last_use = shard.tick;
			}
			for (size_t j = begin; j < end; ++j) {
				const uint64_t local = keys[j] & 63;
				if (it != shard.tiles.end() && ((it->second.valid >> local) & 1) != 0) {
					values[j] = it->second.values[local];
				} else {
					missing.push_back(uint32_t(j));
				}
			}
			begin = end;
		}

		// Evaluate missing nodes in batches, without holding any lock
		for (size_t m0 = 0; m0 < missing.size(); m0 += EVAL_BATCH) {
			const size_t count = std::min(EVAL_BATCH, missing.size() - m0);
			xs.resize(count);
			zs.resize(count);
			out.resize(count);
			for (size_t q = 0; q < count; ++q) {
				const uint64_t key = keys[missing[m0 + q]];
				const int32_t tx = int32_t(int64_t(key >> 28) - int64_t(TILE_OFFSET));
				const int32_t tz = int32_t(int64_t((key >> 6) & TILE_MASK) - int64_t(TILE_OFFSET));
				const uint64_t local = key & 63;
				const int32_t i = tx * TILE_CELLS + int32_t(local >> 3);
				const int32_t k = tz * TILE_CELLS + int32_t(local & 7);
				xs[q] = float(i) * _spacing;
				zs[q] = float(k) * _spacing;
			}
			eval(Span<const float>(xs.data(), count), Span<const float>(zs.data(), count), Span<float>(out.data(), count));
			for (size_t q = 0; q < count; ++q) {
				values[missing[m0 + q]] = out[q];
			}
			_evaluated_node_count.fetch_add(count);
		}

		// Write the evaluated nodes back, one shard lock per run of missing nodes in the same tile
		size_t mb = 0;
		while (mb < missing.size()) {
			const uint64_t tile_key = tile_key_of(keys[missing[mb]]);
			size_t me = mb + 1;
			while (me < missing.size() && tile_key_of(keys[missing[me]]) == tile_key) {
				++me;
			}
			Shard &shard = _shards[shard_index_of(tile_key)];
			MutexLock lock(shard.mutex);
			Tile &tile = shard.tiles[tile_key];
			for (size_t q = mb; q < me; ++q) {
				const uint64_t local = keys[missing[q]] & 63;
				tile.values[local] = values[missing[q]];
				tile.valid |= uint64_t(1) << local;
			}
			++shard.tick;
			tile.last_use = shard.tick;
			if (shard.tiles.size() > _shard_capacity) {
				evict_least_recently_used(shard);
			}
			mb = me;
		}
	}

	void evict_least_recently_used(Shard &shard) {
		const size_t count = std::min(shard.tiles.size(), size_t(std::max(1u, _shard_capacity / 8)));
		StdVector<std::pair<uint64_t, uint64_t>> ages; // (last_use, tile key)
		ages.reserve(shard.tiles.size());
		for (const auto &p : shard.tiles) {
			ages.push_back(std::make_pair(p.second.last_use, p.first));
		}
		std::nth_element(ages.begin(), ages.begin() + (count - 1), ages.end());
		for (size_t i = 0; i < count; ++i) {
			shard.tiles.erase(ages[i].second);
		}
	}

	const float _spacing;
	const unsigned int _max_tiles;
	unsigned int _shard_capacity = 1;
	Shard _shards[SHARDS];
	std::atomic<uint64_t> _evaluated_node_count{ 0 };
};

} // namespace zylann::voxel::pg

#endif // VOXEL_GRAPH_CACHED_2D_FIELD_H
