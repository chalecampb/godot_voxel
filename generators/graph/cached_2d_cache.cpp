#include "cached_2d_cache.h"
#include "../../util/errors.h"
#include "../../util/math/funcs.h"
#include "../../util/profiling.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace zylann::voxel::pg {

namespace {

constexpr int TILE = Cached2DCache::TILE_SIZE;
constexpr int LEVEL_COUNT = Cached2DCache::MAX_LEVEL_LIMIT + 1;

// Process-wide counters, for measurement and tests
std::atomic<uint64_t> g_live_bytes{ 0 };
std::atomic<uint64_t> g_peak_bytes{ 0 };
std::atomic<uint64_t> g_tiles_built{ 0 };
std::atomic<uint64_t> g_node_evaluations{ 0 };
std::atomic<uint64_t> g_tiles_per_level[LEVEL_COUNT];
std::atomic<uint64_t> g_second_stage_runs[LEVEL_COUNT];
std::atomic<uint64_t> g_second_stage_skips[LEVEL_COUNT];
std::atomic<uint64_t> g_sparse_accepts{ 0 };
std::atomic<uint64_t> g_sparse_escalations{ 0 };
std::atomic<int> g_tuning{ 0 };

void add_live_bytes(size_t bytes) {
	const uint64_t now = g_live_bytes.fetch_add(bytes) + bytes;
	uint64_t peak = g_peak_bytes.load();
	while (now > peak && !g_peak_bytes.compare_exchange_weak(peak, now)) {
	}
}

void sub_live_bytes(size_t bytes) {
	g_live_bytes.fetch_sub(bytes);
}

inline float clamp_coordinate(float c) {
	// Written so that NaN maps to the lower limit
	if (!(c >= -Cached2DCache::COORDINATE_LIMIT)) {
		return -Cached2DCache::COORDINATE_LIMIT;
	}
	if (c > Cached2DCache::COORDINATE_LIMIT) {
		return Cached2DCache::COORDINATE_LIMIT;
	}
	return c;
}

inline int32_t tile_coordinate(float clamped) {
	return int32_t(std::floor(clamped / float(TILE)));
}

inline uint64_t make_key(int32_t tx, int32_t tz) {
	return (uint64_t(uint32_t(tx)) << 32) | uint64_t(uint32_t(tz));
}

inline uint32_t shard_index_of(uint64_t key) {
	const uint32_t tx = uint32_t(key >> 32);
	const uint32_t tz = uint32_t(key & 0xffffffffu);
	return ((tx * 73856093u) ^ (tz * 19349663u)) % Cached2DCache::SHARDS;
}

inline float lerp_f(float a, float b, float t) {
	// With no weight on `b`, a non-finite `b` must not leak into the result
	return t == 0.f ? a : a * (1.f - t) + b * t;
}

} // namespace

struct Cached2DCache::Tile {
	int32_t tx = 0;
	int32_t tz = 0;
	int level = 0;
	int cells = TILE; // cells per side: TILE << level
	float min_value = 0.f;
	float max_value = 0.f;
	bool finite = true;
	// (cells + 1)^2 values, row-major, index = iz * (cells + 1) + ix
	StdVector<float> values;

	inline float at(int ix, int iz) const {
		return values[size_t(iz) * size_t(cells + 1) + size_t(ix)];
	}

	size_t get_byte_count() const {
		return sizeof(Tile) + sizeof(Slot_Overhead) + values.size() * sizeof(float);
	}

	void update_range() {
		finite = true;
		min_value = values[0];
		max_value = values[0];
		for (const float v : values) {
			if (!std::isfinite(v)) {
				finite = false;
			}
			min_value = std::min(min_value, v);
			max_value = std::max(max_value, v);
		}
	}

private:
	// Rough cost of the map node and slot holding the tile
	struct Slot_Overhead {
		char bytes[96];
	};
};

struct Cached2DCache::Slot {
	Mutex mutex;
	std::shared_ptr<const Tile> tile;
	std::atomic<bool> ready{ false };
	// Both written under the shard mutex
	uint64_t last_use = 0;
	size_t bytes = 0;
};

struct Cached2DCache::Shard {
	Mutex mutex;
	StdUnorderedMap<uint64_t, std::shared_ptr<Slot>> raw;
	StdUnorderedMap<uint64_t, std::shared_ptr<Slot>> stitched;
	size_t raw_bytes = 0;
	size_t stitched_bytes = 0;
	uint64_t tick = 0;
};

StdString Cached2DCache::validate_params(
		float tolerance,
		int64_t max_level,
		int64_t max_memory_mib,
		int64_t max_cached_lod
) {
	if (!std::isfinite(tolerance) || !(tolerance > 0.f)) {
		return "tolerance must be a finite number above 0";
	}
	if (max_level < 0 || max_level > MAX_LEVEL_LIMIT) {
		return "max_level must be between 0 and 4";
	}
	if (max_memory_mib < 4 || max_memory_mib > 65536) {
		return "max_memory_mib must be between 4 and 65536";
	}
	if (max_cached_lod < 0 || max_cached_lod > 8) {
		return "max_cached_lod must be between 0 and 8";
	}
	return StdString();
}

Cached2DCache::Cached2DCache(const Evaluator &evaluator, const Params &params) :
		_evaluator(evaluator), _params(params) {
	ZN_ASSERT(params.max_level >= 0 && params.max_level <= MAX_LEVEL_LIMIT);
	ZN_ASSERT(std::isfinite(params.tolerance) && params.tolerance > 0.f);
	_shard_budget_stitched = params.max_bytes / 4 * 3 / SHARDS;
	_shard_budget_raw = params.max_bytes / 4 / SHARDS;
	_shards = new Shard[SHARDS];
}

Cached2DCache::~Cached2DCache() {
	size_t bytes = 0;
	for (int i = 0; i < SHARDS; ++i) {
		bytes += _shards[i].raw_bytes + _shards[i].stitched_bytes;
	}
	sub_live_bytes(bytes);
	delete[] _shards;
}

std::shared_ptr<const Cached2DCache::Tile> Cached2DCache::build_raw_tile(int32_t tx, int32_t tz) const {
	ZN_PROFILE_SCOPE();
	thread_local StdVector<float> xs;
	thread_local StdVector<float> zs;
	thread_local StdVector<float> out;

	const float ox = float(int64_t(tx) * TILE);
	const float oz = float(int64_t(tz) * TILE);
	const int tuning = g_tuning.load();
	const bool reuse_centres = (tuning & TUNE_REUSE_CENTRES) != 0;
	const bool adaptive_second_stage = (tuning & TUNE_ADAPTIVE_SECOND_STAGE) != 0;
	const bool sparse_level_0 = (tuning & TUNE_SPARSE_LEVEL_0) != 0;
	const bool sparse_all_levels = (tuning & TUNE_SPARSE_ALL_LEVELS) != 0;
	const bool striped_finest_second_stage = (tuning & TUNE_STRIPED_FINEST_SECOND_STAGE) != 0;

	const auto evaluate_points = [&]() {
		out.resize(xs.size());
		_evaluator.evaluate(
				Span<const float>(xs.data(), xs.size()),
				Span<const float>(zs.data(), zs.size()),
				Span<float>(out.data(), out.size())
		);
		g_node_evaluations.fetch_add(xs.size());
	};

	// Level 0 lattice
	int level = 0;
	StdVector<float> coarse;
	{
		const int n = TILE;
		xs.clear();
		zs.clear();
		for (int j = 0; j <= n; ++j) {
			for (int i = 0; i <= n; ++i) {
				xs.push_back(ox + float(i));
				zs.push_back(oz + float(j));
			}
		}
		evaluate_points();
		coarse = out;
	}

	// Sparse acceptance: a stratified set of probes on the current lattice (edge midpoints on a stride-2 grid and cell
	// centres on a stride-4 grid). The level is accepted when every probe is within half the tolerance; otherwise the
	// full refinement decides.
	const auto sparse_check = [&](int at_level, const StdVector<float> &lattice) -> bool {
		const int n = TILE << at_level;
		const int half_n = n / 2;
		const int centres_per_side = n / 4;
		const auto c = [&lattice, n](int a, int b) { return lattice[size_t(b) * size_t(n + 1) + size_t(a)]; };
		const float h = 1.f / float(1 << at_level);
		xs.clear();
		zs.clear();
		for (int q = 0; q < half_n; ++q) {
			for (int p = 0; p < half_n; ++p) {
				if (((p + q) & 1) == 0) {
					xs.push_back(ox + (float(2 * p) + 0.5f) * h);
					zs.push_back(oz + float(2 * q + 1) * h);
				} else {
					xs.push_back(ox + float(2 * p + 1) * h);
					zs.push_back(oz + (float(2 * q) + 0.5f) * h);
				}
			}
		}
		for (int q = 0; q < centres_per_side; ++q) {
			for (int p = 0; p < centres_per_side; ++p) {
				xs.push_back(ox + (float(4 * p + 2) + 0.5f) * h);
				zs.push_back(oz + (float(4 * q + 2) + 0.5f) * h);
			}
		}
		evaluate_points();
		const float limit = 0.5f * _params.tolerance;
		bool ok = true;
		for (int q = 0; q < half_n && ok; ++q) {
			for (int p = 0; p < half_n; ++p) {
				float predicted;
				float gx;
				float gz;
				if (((p + q) & 1) == 0) {
					const int a = 2 * p;
					const int b = 2 * q + 1;
					predicted = 0.5f * (c(a, b) + c(a + 1, b));
					gx = (c(a + 1, b) - c(a, b)) / h;
					gz = 0.5f * (c(a, b + 1) - c(a, b - 1)) / h;
				} else {
					const int a = 2 * p + 1;
					const int b = 2 * q;
					predicted = 0.5f * (c(a, b) + c(a, b + 1));
					gx = 0.5f * (c(a + 1, b) - c(a - 1, b)) / h;
					gz = (c(a, b + 1) - c(a, b)) / h;
				}
				const float error = std::abs(out[size_t(q * half_n + p)] - predicted) / std::sqrt(1.f + gx * gx + gz * gz);
				if (!(error <= limit)) {
					ok = false;
					break;
				}
			}
		}
		for (int q = 0; q < centres_per_side && ok; ++q) {
			for (int p = 0; p < centres_per_side; ++p) {
				const int a = 4 * p + 2;
				const int b = 4 * q + 2;
				const float predicted = 0.25f * (c(a, b) + c(a + 1, b) + c(a, b + 1) + c(a + 1, b + 1));
				const float gx = 0.5f * (c(a + 1, b) + c(a + 1, b + 1) - c(a, b) - c(a, b + 1)) / h;
				const float gz = 0.5f * (c(a, b + 1) + c(a + 1, b + 1) - c(a, b) - c(a + 1, b)) / h;
				const float error = std::abs(out[size_t(half_n * half_n + q * centres_per_side + p)] - predicted) /
						std::sqrt(1.f + gx * gx + gz * gz);
				if (!(error <= limit)) {
					ok = false;
					break;
				}
			}
		}
		if (ok) {
			g_sparse_accepts.fetch_add(1);
		} else {
			g_sparse_escalations.fetch_add(1);
		}
		return ok;
	};
	bool sparse_accepted = false;
	if (sparse_level_0 && _params.max_level >= 1) {
		sparse_accepted = sparse_check(0, coarse);
	}

	// Centres of the cells of the current fine lattice, kept when the second stage evaluated them and the check
	// failed: the next level needs exactly those positions.
	StdVector<float> centres;
	int centres_cells = 0;

	// Refine while the nodes halfway between the current ones are not well predicted by interpolation
	while (!sparse_accepted && level < _params.max_level) {
		if (level > 0 && sparse_all_levels && sparse_check(level, coarse)) {
			sparse_accepted = true;
			break;
		}
		const int n = TILE << level;
		const int nf = n * 2;
		const float hf = 1.f / float(1 << (level + 1));
		StdVector<float> fine(size_t(nf + 1) * size_t(nf + 1));
		const bool have_centres = reuse_centres && centres_cells * 2 == nf && !centres.empty();
		const auto is_reused_centre = [have_centres](int i, int j) { return have_centres && (i & 1) != 0 && (j & 1) != 0; };

		xs.clear();
		zs.clear();
		for (int j = 0; j <= nf; ++j) {
			for (int i = 0; i <= nf; ++i) {
				if (((i | j) & 1) != 0) {
					if (is_reused_centre(i, j)) {
						fine[size_t(j) * size_t(nf + 1) + size_t(i)] = centres[size_t(j >> 1) * size_t(centres_cells) + size_t(i >> 1)];
					} else {
						xs.push_back(ox + float(i) * hf);
						zs.push_back(oz + float(j) * hf);
					}
				} else {
					fine[size_t(j) * size_t(nf + 1) + size_t(i)] = coarse[size_t(j / 2) * size_t(n + 1) + size_t(i / 2)];
				}
			}
		}
		evaluate_points();
		{
			size_t k = 0;
			for (int j = 0; j <= nf; ++j) {
				for (int i = 0; i <= nf; ++i) {
					if (((i | j) & 1) != 0 && !is_reused_centre(i, j)) {
						fine[size_t(j) * size_t(nf + 1) + size_t(i)] = out[k++];
					}
				}
			}
		}
		centres.clear();
		centres_cells = 0;

		bool accepted = true;
		float max_error = 0.f;
		for (int j = 0; j <= nf && accepted; ++j) {
			for (int i = 0; i <= nf; ++i) {
				if (((i | j) & 1) == 0) {
					continue;
				}
				const int ci = i >> 1;
				const int cj = j >> 1;
				const auto c = [&coarse, n](int a, int b) { return coarse[size_t(b) * size_t(n + 1) + size_t(a)]; };
				float predicted;
				if ((i & 1) != 0 && (j & 1) != 0) {
					predicted = 0.25f * (c(ci, cj) + c(ci + 1, cj) + c(ci, cj + 1) + c(ci + 1, cj + 1));
				} else if ((i & 1) != 0) {
					predicted = 0.5f * (c(ci, cj) + c(ci + 1, cj));
				} else {
					predicted = 0.5f * (c(ci, cj) + c(ci, cj + 1));
				}
				const auto f = [&fine, nf](int a, int b) { return fine[size_t(b) * size_t(nf + 1) + size_t(a)]; };
				const float value = f(i, j);
				const int i0 = std::max(i - 1, 0);
				const int i1 = std::min(i + 1, nf);
				const int j0 = std::max(j - 1, 0);
				const int j1 = std::min(j + 1, nf);
				const float gx = (f(i1, j) - f(i0, j)) / (float(i1 - i0) * hf);
				const float gz = (f(i, j1) - f(i, j0)) / (float(j1 - j0) * hf);
				const float error = std::abs(value - predicted) / std::sqrt(1.f + gx * gx + gz * gz);
				// Written so that NaN is never accepted
				if (!(error <= _params.tolerance)) {
					accepted = false;
					break;
				}
				max_error = std::max(max_error, error);
			}
		}
		if (accepted) {
			if (adaptive_second_stage && max_error < 0.25f * _params.tolerance) {
				g_second_stage_skips[level].fetch_add(1);
			} else {
				g_second_stage_runs[level].fetch_add(1);
				// Second stage. Features narrower than the cells can hide from the midpoints of the coarse level, so
				// the centres of the finer cells are checked against the finer lattice before the level is trusted.
				const int cells = nf;
				// At the finest lattice the cells are 1/16 m wide, so a diagonal stripe of a quarter of the cells
				// still crosses every feature wider than four cells in both directions.
				const bool stripe = striped_finest_second_stage && level + 1 >= _params.max_level;
				xs.clear();
				zs.clear();
				for (int b = 0; b < cells; ++b) {
					for (int a = 0; a < cells; ++a) {
						if (stripe && ((a - b) & 3) != 0) {
							continue;
						}
						xs.push_back(ox + (float(a) + 0.5f) * hf);
						zs.push_back(oz + (float(b) + 0.5f) * hf);
					}
				}
				evaluate_points();
				size_t next_probe = 0;
				const auto f = [&fine, nf](int a, int b) { return fine[size_t(b) * size_t(nf + 1) + size_t(a)]; };
				for (int b = 0; b < cells && accepted; ++b) {
					for (int a = 0; a < cells; ++a) {
						const float f00 = f(a, b);
						const float f10 = f(a + 1, b);
						const float f01 = f(a, b + 1);
						const float f11 = f(a + 1, b + 1);
						const float predicted = 0.25f * (f00 + f10 + f01 + f11);
						const float gx = (f10 + f11 - f00 - f01) / (2.f * hf);
						const float gz = (f01 + f11 - f00 - f10) / (2.f * hf);
						if (stripe && ((a - b) & 3) != 0) {
							continue;
						}
						const float value = out[next_probe++];
						const float error = std::abs(value - predicted) / std::sqrt(1.f + gx * gx + gz * gz);
						if (!(error <= _params.tolerance)) {
							accepted = false;
							break;
						}
					}
				}
				if (!accepted && reuse_centres && !stripe) {
					centres = out;
					centres_cells = cells;
				}
			}
		}
		if (accepted) {
			break;
		}
		coarse = std::move(fine);
		++level;
	}

	std::shared_ptr<Tile> tile = std::make_shared<Tile>();
	tile->tx = tx;
	tile->tz = tz;
	tile->level = level;
	tile->cells = TILE << level;
	tile->values = std::move(coarse);
	tile->update_range();
	g_tiles_built.fetch_add(1);
	g_tiles_per_level[level].fetch_add(1);
	return tile;
}

std::shared_ptr<const Cached2DCache::Tile> Cached2DCache::build_stitched_tile(int32_t tx, int32_t tz) const {
	ZN_PROFILE_SCOPE();
	const std::shared_ptr<const Tile> raw = get_tile(false, tx, tz);
	std::shared_ptr<Tile> tile = std::make_shared<Tile>(*raw);
	const int n = tile->cells;

	// A tile finer than its neighbour takes the neighbour's edge, so both sides of the edge agree exactly.
	// The neighbour's own raw lattice is used, so no tile ever depends on a tile that depends on it.
	enum Edge { LEFT, RIGHT, DOWN, UP };
	const int32_t dx[4] = { -1, 1, 0, 0 };
	const int32_t dz[4] = { 0, 0, -1, 1 };
	for (int e = 0; e < 4; ++e) {
		const std::shared_ptr<const Tile> nb = get_tile(false, tx + dx[e], tz + dz[e]);
		if (nb->level >= raw->level) {
			continue;
		}
		const int ratio = 1 << (raw->level - nb->level);
		const int nn = nb->cells;
		for (int k = 0; k <= n; ++k) {
			const int c = k / ratio;
			const int r = k % ratio;
			const int c1 = std::min(c + 1, nn);
			float a;
			float b;
			switch (e) {
				case LEFT:
					a = nb->at(nn, c);
					b = nb->at(nn, c1);
					break;
				case RIGHT:
					a = nb->at(0, c);
					b = nb->at(0, c1);
					break;
				case DOWN:
					a = nb->at(c, nn);
					b = nb->at(c1, nn);
					break;
				default:
					a = nb->at(c, 0);
					b = nb->at(c1, 0);
					break;
			}
			const float v = lerp_f(a, b, float(r) / float(ratio));
			switch (e) {
				case LEFT:
					tile->values[size_t(k) * size_t(n + 1)] = v;
					break;
				case RIGHT:
					tile->values[size_t(k) * size_t(n + 1) + size_t(n)] = v;
					break;
				case DOWN:
					tile->values[size_t(k)] = v;
					break;
				default:
					tile->values[size_t(n) * size_t(n + 1) + size_t(k)] = v;
					break;
			}
		}
	}
	tile->update_range();
	return tile;
}

std::shared_ptr<const Cached2DCache::Tile> Cached2DCache::get_tile(bool stitched, int32_t tx, int32_t tz) const {
	const uint64_t key = make_key(tx, tz);
	Shard &shard = _shards[shard_index_of(key)];

	std::shared_ptr<Slot> slot;
	{
		MutexLock lock(shard.mutex);
		StdUnorderedMap<uint64_t, std::shared_ptr<Slot>> &map = stitched ? shard.stitched : shard.raw;
		const auto it = map.find(key);
		if (it == map.end()) {
			slot = std::make_shared<Slot>();
			map.emplace(key, slot);
		} else {
			slot = it->second;
		}
		slot->last_use = ++shard.tick;
		if (slot->ready.load(std::memory_order_acquire)) {
			return slot->tile;
		}
	}

	// Concurrent requests for the same tile wait here while one of them builds it. Raw tiles wait for nothing, and
	// stitched tiles only wait for raw tiles, so there is no cycle.
	MutexLock slot_lock(slot->mutex);
	if (slot->ready.load(std::memory_order_acquire)) {
		return slot->tile;
	}
	const std::shared_ptr<const Tile> tile = stitched ? build_stitched_tile(tx, tz) : build_raw_tile(tx, tz);
	slot->tile = tile;
	const size_t bytes = tile->get_byte_count();
	{
		MutexLock lock(shard.mutex);
		slot->bytes = bytes;
		if (stitched) {
			shard.stitched_bytes += bytes;
		} else {
			shard.raw_bytes += bytes;
		}
		add_live_bytes(bytes);
		slot->ready.store(true, std::memory_order_release);
		evict(shard, stitched);
	}
	return tile;
}

// Must be called with the shard mutex held. Drops the least recently used finished tiles until the shard is at 80 % of
// its budget, so the cost of sorting is paid once per many insertions.
void Cached2DCache::evict(Shard &shard, bool stitched) const {
	StdUnorderedMap<uint64_t, std::shared_ptr<Slot>> &map = stitched ? shard.stitched : shard.raw;
	size_t &bytes = stitched ? shard.stitched_bytes : shard.raw_bytes;
	const size_t budget = stitched ? _shard_budget_stitched : _shard_budget_raw;
	if (bytes <= budget) {
		return;
	}
	const size_t target = budget / 10 * 8;

	StdVector<std::pair<uint64_t, uint64_t>> by_age; // (last_use, key)
	by_age.reserve(map.size());
	for (const auto &p : map) {
		if (p.second->ready.load(std::memory_order_acquire)) {
			by_age.push_back(std::make_pair(p.second->last_use, p.first));
		}
	}
	std::sort(by_age.begin(), by_age.end());
	for (const auto &age : by_age) {
		if (bytes <= target) {
			break;
		}
		const auto it = map.find(age.second);
		const size_t freed = it->second->bytes;
		bytes -= freed;
		sub_live_bytes(freed);
		map.erase(it);
	}
}

void Cached2DCache::sample(Span<const float> x, Span<const float> z, Span<float> out) const {
	ZN_ASSERT(x.size() == z.size());
	ZN_ASSERT(x.size() == out.size());

	struct Held {
		uint64_t key;
		std::shared_ptr<const Tile> tile;
	};
	// The few tiles a batch touches. References are dropped before returning.
	thread_local StdVector<Held> held;
	held.clear();
	size_t last = 0;

	for (size_t j = 0; j < x.size(); ++j) {
		const float cx = clamp_coordinate(x[j]);
		const float cz = clamp_coordinate(z[j]);
		const int32_t tx = tile_coordinate(cx);
		const int32_t tz = tile_coordinate(cz);
		const uint64_t key = make_key(tx, tz);

		const Tile *tile = nullptr;
		if (!held.empty() && held[last].key == key) {
			tile = held[last].tile.get();
		} else {
			for (size_t h = 0; h < held.size(); ++h) {
				if (held[h].key == key) {
					last = h;
					tile = held[h].tile.get();
					break;
				}
			}
			if (tile == nullptr) {
				held.push_back(Held{ key, get_tile(true, tx, tz) });
				last = held.size() - 1;
				tile = held[last].tile.get();
			}
		}

		const float scale = float(1 << tile->level);
		const float sx = (cx - float(int64_t(tx) * TILE)) * scale;
		const float sz = (cz - float(int64_t(tz) * TILE)) * scale;
		const int ix = std::min(int(sx), tile->cells - 1);
		const int iz = std::min(int(sz), tile->cells - 1);
		const float wx = sx - float(ix);
		const float wz = sz - float(iz);

		const float a = lerp_f(tile->at(ix, iz), tile->at(ix + 1, iz), wx);
		const float b = lerp_f(tile->at(ix, iz + 1), tile->at(ix + 1, iz + 1), wx);
		out[j] = lerp_f(a, b, wz);
	}
	held.clear();
}

bool Cached2DCache::try_get_range(math::Interval x, math::Interval z, math::Interval &out) const {
	if (!std::isfinite(x.min) || !std::isfinite(x.max) || !std::isfinite(z.min) || !std::isfinite(z.max)) {
		return false;
	}
	const int32_t tx0 = tile_coordinate(clamp_coordinate(x.min));
	const int32_t tx1 = tile_coordinate(clamp_coordinate(x.max));
	const int32_t tz0 = tile_coordinate(clamp_coordinate(z.min));
	const int32_t tz1 = tile_coordinate(clamp_coordinate(z.max));
	const int64_t count = (int64_t(tx1) - tx0 + 1) * (int64_t(tz1) - tz0 + 1);
	if (count <= 0 || count > MAX_RANGE_TILES) {
		return false;
	}

	float min_v = 0.f;
	float max_v = 0.f;
	bool first = true;
	for (int32_t tz = tz0; tz <= tz1; ++tz) {
		for (int32_t tx = tx0; tx <= tx1; ++tx) {
			const std::shared_ptr<const Tile> tile = get_tile(true, tx, tz);
			// A non-finite node would poison the bounds, so the caller must analyse the function instead
			if (!tile->finite) {
				return false;
			}
			min_v = first ? tile->min_value : std::min(min_v, tile->min_value);
			max_v = first ? tile->max_value : std::max(max_v, tile->max_value);
			first = false;
		}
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

int Cached2DCache::get_level_at(float x, float z) const {
	const int32_t tx = tile_coordinate(clamp_coordinate(x));
	const int32_t tz = tile_coordinate(clamp_coordinate(z));
	return get_tile(true, tx, tz)->level;
}

unsigned int Cached2DCache::get_tile_count() const {
	unsigned int count = 0;
	for (int i = 0; i < SHARDS; ++i) {
		MutexLock lock(_shards[i].mutex);
		count += _shards[i].stitched.size();
	}
	return count;
}

size_t Cached2DCache::get_byte_count() const {
	size_t bytes = 0;
	for (int i = 0; i < SHARDS; ++i) {
		MutexLock lock(_shards[i].mutex);
		bytes += _shards[i].raw_bytes + _shards[i].stitched_bytes;
	}
	return bytes;
}

Cached2DCache::Stats Cached2DCache::get_global_stats() {
	Stats s;
	s.live_bytes = g_live_bytes.load();
	s.peak_bytes = g_peak_bytes.load();
	s.tiles_built = g_tiles_built.load();
	s.node_evaluations = g_node_evaluations.load();
	for (int i = 0; i < LEVEL_COUNT; ++i) {
		s.tiles_per_level[i] = g_tiles_per_level[i].load();
		s.second_stage_runs[i] = g_second_stage_runs[i].load();
		s.second_stage_skips[i] = g_second_stage_skips[i].load();
	}
	s.sparse_accepts = g_sparse_accepts.load();
	s.sparse_escalations = g_sparse_escalations.load();
	return s;
}

void Cached2DCache::reset_global_peak() {
	g_peak_bytes.store(g_live_bytes.load());
	g_tiles_built.store(0);
	g_node_evaluations.store(0);
	for (int i = 0; i < LEVEL_COUNT; ++i) {
		g_tiles_per_level[i].store(0);
		g_second_stage_runs[i].store(0);
		g_second_stage_skips[i].store(0);
	}
	g_sparse_accepts.store(0);
	g_sparse_escalations.store(0);
}

void Cached2DCache::set_tuning(int flags) {
	g_tuning.store(flags);
}

} // namespace zylann::voxel::pg
