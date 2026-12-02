#include "instancer_exclusion_index.h"
#include "../../util/errors.h"

#include <algorithm>
#include <cmath>

namespace zylann::voxel {

namespace {

constexpr float PI_F = 3.14159265358979323846f;

inline bool is_finite(const float v) {
	return std::isfinite(v);
}

inline bool is_finite(const Vector3f &v) {
	return is_finite(v.x) && is_finite(v.y) && is_finite(v.z);
}

} // namespace

bool InstancerExclusionVolume::is_valid() const {
	if (!is_finite(center)) {
		return false;
	}

	for (const int id : item_ids) {
		if (id < 0) {
			return false;
		}
	}

	switch (shape) {
		case SHAPE_SPHERE:
			return is_finite(radius) && radius > 0.f;

		case SHAPE_BOX:
			return is_finite(half_extents) && half_extents.x > 0.f && half_extents.y > 0.f && half_extents.z > 0.f &&
					is_finite(yaw);

		case SHAPE_VERTICAL_SECTOR: {
			if (!is_finite(radius) || radius <= 0.f) {
				return false;
			}
			if (!is_finite(direction_x) || !is_finite(direction_z)) {
				return false;
			}
			const float length_squared = direction_x * direction_x + direction_z * direction_z;
			if (std::abs(length_squared - 1.f) > 1e-3f) {
				return false;
			}
			if (!is_finite(half_angle) || half_angle <= 0.f || half_angle > PI_F) {
				return false;
			}
			if (!is_finite(min_y) || !is_finite(max_y) || min_y > max_y) {
				return false;
			}
			return true;
		}

		default:
			return false;
	}
}

bool InstancerExclusionVolume::contains(const Vector3f p) const {
	const Vector3f d = p - center;

	switch (shape) {
		case SHAPE_SPHERE:
			return d.x * d.x + d.y * d.y + d.z * d.z <= radius * radius;

		case SHAPE_BOX: {
			// Rotate the point into the local space of the box. This is the inverse of `Basis(Vector3.UP, yaw)`.
			float lx = d.x;
			float lz = d.z;
			if (yaw != 0.f) {
				const float c = std::cos(yaw);
				const float s = std::sin(yaw);
				lx = d.x * c - d.z * s;
				lz = d.x * s + d.z * c;
			}
			return std::abs(lx) <= half_extents.x && std::abs(d.y) <= half_extents.y && std::abs(lz) <= half_extents.z;
		}

		case SHAPE_VERTICAL_SECTOR: {
			if (p.y < min_y || p.y > max_y) {
				return false;
			}
			const float distance_squared = d.x * d.x + d.z * d.z;
			if (distance_squared > radius * radius) {
				return false;
			}
			if (distance_squared == 0.f) {
				// The apex belongs to the sector
				return true;
			}
			if (half_angle >= PI_F) {
				return true;
			}
			const float distance = std::sqrt(distance_squared);
			const float along_direction = d.x * direction_x + d.z * direction_z;
			return along_direction >= std::cos(half_angle) * distance;
		}

		default:
			return false;
	}
}

Box3f InstancerExclusionVolume::get_bounds() const {
	switch (shape) {
		case SHAPE_SPHERE:
			return Box3f::from_center_half_size(center, Vector3f(radius, radius, radius));

		case SHAPE_BOX: {
			float ex = half_extents.x;
			float ez = half_extents.z;
			if (yaw != 0.f) {
				const float c = std::abs(std::cos(yaw));
				const float s = std::abs(std::sin(yaw));
				// A tiny margin so rounding can't leave a contained point outside of the bounds
				const float margin = 1e-4f;
				ex = c * half_extents.x + s * half_extents.z + margin;
				ez = s * half_extents.x + c * half_extents.z + margin;
			}
			return Box3f::from_center_half_size(center, Vector3f(ex, half_extents.y, ez));
		}

		case SHAPE_VERTICAL_SECTOR:
			return Box3f::from_min_max(
					Vector3f(center.x - radius, min_y, center.z - radius),
					Vector3f(center.x + radius, max_y, center.z + radius)
			);

		default:
			return Box3f();
	}
}

bool InstancerExclusionVolume::applies_to_item(const int item_id) const {
	if (item_ids.size() == 0) {
		return true;
	}
	for (const int id : item_ids) {
		if (id == item_id) {
			return true;
		}
	}
	return false;
}

// Index

void InstancerExclusionIndex::set_cell_size(const int size) {
	ZN_ASSERT_RETURN(size > 0);
	if (size == _cell_size) {
		return;
	}
	_cell_size = size;
	rebuild_cells();
}

int InstancerExclusionIndex::get_cell_size() const {
	return _cell_size;
}

bool InstancerExclusionIndex::get_cell_range(const Box3f &bounds, CellRange &out_range) const {
	// Doubles, so nothing overflows before we can tell the box is too large
	const double cs = _cell_size;
	const double min_x = std::floor(double(bounds.min.x) / cs);
	const double min_y = std::floor(double(bounds.min.y) / cs);
	const double min_z = std::floor(double(bounds.min.z) / cs);
	const double max_x = std::floor(double(bounds.max.x) / cs);
	const double max_y = std::floor(double(bounds.max.y) / cs);
	const double max_z = std::floor(double(bounds.max.z) / cs);

	const double limit = 1.0e9;
	if (!(std::abs(min_x) < limit && std::abs(min_y) < limit && std::abs(min_z) < limit && std::abs(max_x) < limit &&
		  std::abs(max_y) < limit && std::abs(max_z) < limit)) {
		return false;
	}

	const double count_x = max_x - min_x + 1.0;
	const double count_y = max_y - min_y + 1.0;
	const double count_z = max_z - min_z + 1.0;
	if (count_x * count_y * count_z > double(MAX_CELLS_PER_VOLUME)) {
		return false;
	}

	out_range.min = Vector3i(int(min_x), int(min_y), int(min_z));
	out_range.max = Vector3i(int(max_x), int(max_y), int(max_z));
	return true;
}

void InstancerExclusionIndex::add_to_cells(const int64_t key, const CellRange &range) {
	Vector3i pos;
	for (pos.z = range.min.z; pos.z <= range.max.z; ++pos.z) {
		for (pos.y = range.min.y; pos.y <= range.max.y; ++pos.y) {
			for (pos.x = range.min.x; pos.x <= range.max.x; ++pos.x) {
				_cells[pos].push_back(key);
			}
		}
	}
}

void InstancerExclusionIndex::remove_from_cells(const int64_t key, const CellRange &range) {
	Vector3i pos;
	for (pos.z = range.min.z; pos.z <= range.max.z; ++pos.z) {
		for (pos.y = range.min.y; pos.y <= range.max.y; ++pos.y) {
			for (pos.x = range.min.x; pos.x <= range.max.x; ++pos.x) {
				auto it = _cells.find(pos);
				if (it == _cells.end()) {
					continue;
				}
				StdVector<int64_t> &keys = it->second;
				keys.erase(std::remove(keys.begin(), keys.end(), key), keys.end());
				if (keys.size() == 0) {
					_cells.erase(it);
				}
			}
		}
	}
}

void InstancerExclusionIndex::rebuild_cells() {
	_cells.clear();
	for (const auto &kv : _volumes) {
		CellRange range;
		// If the cell size changed, a volume could now cover more cells than the limit. That limit is there to keep
		// updates cheap, so being above it after such a change is tolerated.
		if (get_cell_range(kv.second.bounds, range)) {
			add_to_cells(kv.first, range);
		}
	}
}

InstancerExclusionIndex::SetResult InstancerExclusionIndex::set_volume(
		const int64_t key,
		const InstancerExclusionVolume &volume
) {
	if (!volume.is_valid()) {
		return SET_INVALID;
	}

	const Box3f bounds = volume.get_bounds();
	CellRange new_range;
	if (!get_cell_range(bounds, new_range)) {
		return SET_TOO_LARGE;
	}

	// Everything is checked, the state can change now

	auto it = _volumes.find(key);
	if (it != _volumes.end()) {
		CellRange old_range;
		if (get_cell_range(it->second.bounds, old_range)) {
			remove_from_cells(key, old_range);
		}
		it->second.volume = volume;
		it->second.bounds = bounds;
	} else {
		Entry e;
		e.volume = volume;
		e.bounds = bounds;
		_volumes.insert({ key, std::move(e) });
	}

	add_to_cells(key, new_range);
	return SET_OK;
}

bool InstancerExclusionIndex::remove_volume(const int64_t key) {
	auto it = _volumes.find(key);
	if (it == _volumes.end()) {
		return false;
	}
	CellRange range;
	if (get_cell_range(it->second.bounds, range)) {
		remove_from_cells(key, range);
	}
	_volumes.erase(it);
	return true;
}

void InstancerExclusionIndex::clear() {
	_volumes.clear();
	_cells.clear();
}

size_t InstancerExclusionIndex::get_volume_count() const {
	return _volumes.size();
}

bool InstancerExclusionIndex::has_volume(const int64_t key) const {
	return _volumes.find(key) != _volumes.end();
}

void InstancerExclusionIndex::get_all_volumes(StdVector<InstancerExclusionVolume> &out) const {
	for (const auto &kv : _volumes) {
		out.push_back(kv.second.volume);
	}
}

const InstancerExclusionVolume *InstancerExclusionIndex::get_volume(const int64_t key) const {
	auto it = _volumes.find(key);
	if (it == _volumes.end()) {
		return nullptr;
	}
	return &it->second.volume;
}

bool InstancerExclusionIndex::get_volume_bounds(const int64_t key, Box3f &out_bounds) const {
	auto it = _volumes.find(key);
	if (it == _volumes.end()) {
		return false;
	}
	out_bounds = it->second.bounds;
	return true;
}

Box3f InstancerExclusionIndex::get_block_box(const Vector3i block_position, const int lod_index, const int cell_size) {
	const float size = float(cell_size * (1 << lod_index));
	const Vector3f min(float(block_position.x) * size, float(block_position.y) * size, float(block_position.z) * size);
	return Box3f::from_min_size(min, Vector3f(size, size, size));
}

bool InstancerExclusionIndex::intersects(const Box3f &a, const Box3f &b) {
	return a.min.x <= b.max.x && a.max.x >= b.min.x && a.min.y <= b.max.y && a.max.y >= b.min.y && a.min.z <= b.max.z &&
			a.max.z >= b.min.z;
}

void InstancerExclusionIndex::collect_entries_for_block(
		const Vector3i block_position,
		const int lod_index,
		const int item_id,
		const bool filter_by_item,
		StdVector<const Entry *> &out_entries,
		StdVector<int64_t> *out_keys
) const {
	if (_volumes.size() == 0) {
		return;
	}

	const Box3f block_box = get_block_box(block_position, lod_index, _cell_size);

	const auto accept = [&](const int64_t key, const Entry &e) {
		if (!intersects(e.bounds, block_box)) {
			return;
		}
		if (filter_by_item && !e.volume.applies_to_item(item_id)) {
			return;
		}
		out_entries.push_back(&e);
		if (out_keys != nullptr) {
			out_keys->push_back(key);
		}
	};

	// Cells touched by the block. Both ends are included, because a volume or an instance lying exactly on the border
	// of a block is covered by the cell on the other side as well.
	const int lod_factor = 1 << lod_index;
	const Vector3i min_cell = block_position * lod_factor;
	const Vector3i max_cell = min_cell + Vector3i(lod_factor, lod_factor, lod_factor);
	const int64_t side = int64_t(lod_factor) + 1;
	const int64_t cell_count = side * side * side;

	if (cell_count > int64_t(_volumes.size())) {
		// Large block compared to the number of volumes: ask the volumes
		for (const auto &kv : _volumes) {
			accept(kv.first, kv.second);
		}
		return;
	}

	// Ask the cells
	StdVector<int64_t> found;
	Vector3i pos;
	for (pos.z = min_cell.z; pos.z <= max_cell.z; ++pos.z) {
		for (pos.y = min_cell.y; pos.y <= max_cell.y; ++pos.y) {
			for (pos.x = min_cell.x; pos.x <= max_cell.x; ++pos.x) {
				auto it = _cells.find(pos);
				if (it == _cells.end()) {
					continue;
				}
				for (const int64_t key : it->second) {
					found.push_back(key);
				}
			}
		}
	}
	// A volume can be in several cells
	std::sort(found.begin(), found.end());
	found.erase(std::unique(found.begin(), found.end()), found.end());
	for (const int64_t key : found) {
		auto it = _volumes.find(key);
		if (it != _volumes.end()) {
			accept(key, it->second);
		}
	}
}

void InstancerExclusionIndex::get_volumes_intersecting_block(
		const Vector3i block_position,
		const int lod_index,
		StdVector<int64_t> &out_keys
) const {
	StdVector<const Entry *> entries;
	collect_entries_for_block(block_position, lod_index, 0, false, entries, &out_keys);
}

void InstancerExclusionIndex::get_volumes_for_block_and_item(
		const Vector3i block_position,
		const int lod_index,
		const int item_id,
		StdVector<int64_t> &out_keys
) const {
	StdVector<const Entry *> entries;
	collect_entries_for_block(block_position, lod_index, item_id, true, entries, &out_keys);
}

InstancerExclusionIndex::FilterStats InstancerExclusionIndex::filter_transforms(
		const int item_id,
		const Vector3i block_position,
		const int lod_index,
		StdVector<Transform3f> &transforms
) const {
	FilterStats stats;
	if (transforms.size() == 0) {
		return stats;
	}

	StdVector<const Entry *> entries;
	collect_entries_for_block(block_position, lod_index, item_id, true, entries, nullptr);
	if (entries.size() == 0) {
		return stats;
	}

	const Vector3f block_origin = get_block_box(block_position, lod_index, _cell_size).min;

	size_t write_index = 0;
	for (size_t read_index = 0; read_index < transforms.size(); ++read_index) {
		const Vector3f p = transforms[read_index].origin + block_origin;
		bool excluded = false;
		for (const Entry *e : entries) {
			++stats.tests;
			if (e->volume.contains(p)) {
				excluded = true;
				break;
			}
		}
		if (excluded) {
			++stats.removed;
		} else {
			if (write_index != read_index) {
				transforms[write_index] = transforms[read_index];
			}
			++write_index;
		}
	}
	transforms.resize(write_index);
	return stats;
}

InstancerExclusionIndex::FilterStats InstancerExclusionIndex::find_excluded_positions(
		const int item_id,
		const Vector3i block_position,
		const int lod_index,
		Span<const Vector3f> local_positions,
		StdVector<uint32_t> &out_removed_indices
) const {
	FilterStats stats;
	out_removed_indices.clear();
	if (local_positions.size() == 0) {
		return stats;
	}

	StdVector<const Entry *> entries;
	collect_entries_for_block(block_position, lod_index, item_id, true, entries, nullptr);
	if (entries.size() == 0) {
		return stats;
	}

	for (size_t i = 0; i < local_positions.size(); ++i) {
		for (const Entry *e : entries) {
			++stats.tests;
			if (e->volume.contains(local_positions[i])) {
				out_removed_indices.push_back(i);
				++stats.removed;
				break;
			}
		}
	}
	return stats;
}

size_t InstancerExclusionIndex::get_indexed_cell_count() const {
	size_t count = 0;
	for (const auto &kv : _cells) {
		count += kv.second.size();
	}
	return count;
}

bool InstancerExclusionIndex::is_cell_index_consistent() const {
	// Every key in a cell is a known volume whose range includes the cell
	size_t expected_pairs = 0;
	for (const auto &kv : _volumes) {
		CellRange range;
		if (!get_cell_range(kv.second.bounds, range)) {
			continue;
		}
		Vector3i pos;
		for (pos.z = range.min.z; pos.z <= range.max.z; ++pos.z) {
			for (pos.y = range.min.y; pos.y <= range.max.y; ++pos.y) {
				for (pos.x = range.min.x; pos.x <= range.max.x; ++pos.x) {
					auto it = _cells.find(pos);
					if (it == _cells.end()) {
						return false;
					}
					const StdVector<int64_t> &keys = it->second;
					if (std::count(keys.begin(), keys.end(), kv.first) != 1) {
						return false;
					}
					++expected_pairs;
				}
			}
		}
	}
	return expected_pairs == get_indexed_cell_count();
}

// Refresh queue

size_t InstancerExclusionRefreshKeyHasher::operator()(const InstancerExclusionRefreshKey &k) const {
	size_t h = size_t(k.layer_id) * 73856093u;
	h ^= size_t(k.block_position.x) * 19349663u;
	h ^= size_t(k.block_position.y) * 83492791u;
	h ^= size_t(k.block_position.z) * 2654435761u;
	h ^= size_t(k.lod_index) * 40503u;
	return h;
}

void InstancerExclusionRefreshQueue::push(
		const InstancerExclusionRefreshKey &key,
		const InstancerExclusionRefreshAction action
) {
	auto it = _actions.find(key);
	if (it != _actions.end()) {
		// Already queued, keeps its position. Regenerating covers filtering, never the opposite.
		if (action == EXCLUSION_REFRESH_REGENERATE) {
			it->second = EXCLUSION_REFRESH_REGENERATE;
		}
		return;
	}
	_actions.insert({ key, action });
	_order.push_back(key);
}

void InstancerExclusionRefreshQueue::pop_batch(
		const unsigned int max_count,
		StdVector<InstancerExclusionRefreshEntry> &out
) {
	out.clear();

	while (out.size() < max_count && _head < _order.size()) {
		const InstancerExclusionRefreshKey key = _order[_head];
		++_head;

		auto it = _actions.find(key);
		ZN_ASSERT_CONTINUE(it != _actions.end());

		InstancerExclusionRefreshEntry e;
		e.key = key;
		e.action = it->second;
		out.push_back(e);
		_actions.erase(it);
	}

	if (_head == _order.size()) {
		_order.clear();
		_head = 0;

	} else if (_head >= 1024 && _head * 2 >= _order.size()) {
		// Avoid growing forever
		_order.erase(_order.begin(), _order.begin() + _head);
		_head = 0;
	}
}

size_t InstancerExclusionRefreshQueue::size() const {
	return _order.size() - _head;
}

void InstancerExclusionRefreshQueue::clear() {
	_order.clear();
	_head = 0;
	_actions.clear();
}

bool InstancerExclusionRefreshQueue::get_action_for_volume_change(
		const Box3f *old_bounds,
		const Box3f *new_bounds,
		const Box3f &block_box,
		InstancerExclusionRefreshAction &out_action
) {
	if (old_bounds != nullptr && InstancerExclusionIndex::intersects(*old_bounds, block_box)) {
		// The old volume may have removed instances in this block. Only generating them again can bring them back.
		out_action = EXCLUSION_REFRESH_REGENERATE;
		return true;
	}
	if (new_bounds != nullptr && InstancerExclusionIndex::intersects(*new_bounds, block_box)) {
		out_action = EXCLUSION_REFRESH_REFILTER;
		return true;
	}
	return false;
}

} // namespace zylann::voxel
