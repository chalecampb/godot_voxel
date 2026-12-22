#include "cached_2d_cache.h"
#include "../../util/errors.h"

namespace zylann::voxel::pg {

// Stub: tests first. The real implementation follows in the next commit.

struct Cached2DCache::Tile {};
struct Cached2DCache::Slot {};
struct Cached2DCache::Shard {};

StdString Cached2DCache::validate_params(float, int64_t, int64_t, int64_t) {
	return StdString();
}

Cached2DCache::Cached2DCache(const Evaluator &evaluator, const Params &params) :
		_evaluator(evaluator), _params(params), _shard_budget_stitched(0), _shard_budget_raw(0), _shards(nullptr) {}

Cached2DCache::~Cached2DCache() {}

void Cached2DCache::sample(Span<const float>, Span<const float>, Span<float> out) const {
	for (float &v : out) {
		v = 0.f;
	}
}

bool Cached2DCache::try_get_range(math::Interval, math::Interval, math::Interval &) const {
	return false;
}

int Cached2DCache::get_level_at(float, float) const {
	return -1;
}

unsigned int Cached2DCache::get_tile_count() const {
	return 0;
}

size_t Cached2DCache::get_byte_count() const {
	return 0;
}

Cached2DCache::Stats Cached2DCache::get_global_stats() {
	return Stats();
}

void Cached2DCache::reset_global_peak() {}

std::shared_ptr<const Cached2DCache::Tile> Cached2DCache::get_tile(bool, int32_t, int32_t) const {
	return nullptr;
}
std::shared_ptr<const Cached2DCache::Tile> Cached2DCache::build_raw_tile(int32_t, int32_t) const {
	return nullptr;
}
std::shared_ptr<const Cached2DCache::Tile> Cached2DCache::build_stitched_tile(int32_t, int32_t) const {
	return nullptr;
}
void Cached2DCache::evict(Shard &, bool) const {}

} // namespace zylann::voxel::pg
