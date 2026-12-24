#ifndef VOXEL_INSTANCER_EXCLUSION_INDEX_H
#define VOXEL_INSTANCER_EXCLUSION_INDEX_H

#include "../../util/containers/span.h"
#include "../../util/containers/std_unordered_map.h"
#include "../../util/containers/std_vector.h"
#include "../../util/math/box3f.h"
#include "../../util/math/transform3f.h"
#include "../../util/math/vector3f.h"
#include "../../util/math/vector3i.h"

#include <cstddef>
#include <cstdint>

namespace zylann::voxel {

// Pure data and algorithms behind the exclusion volumes of `VoxelInstancer`. It has no dependency on nodes, so it can
// be tested on its own. All coordinates are in the local space of the instancer.

// A region in which instances must not be published.
struct InstancerExclusionVolume {
	enum Shape { //
		SHAPE_SPHERE,
		SHAPE_BOX,
		SHAPE_VERTICAL_SECTOR
	};

	Shape shape = SHAPE_SPHERE;
	Vector3f center;
	// Sphere and sector
	float radius = 0.f;
	// Box
	Vector3f half_extents;
	// Box: rotation around +Y, in radians. 0 is axis-aligned. Positive angles follow `Basis(Vector3.UP, yaw)`.
	float yaw = 0.f;
	// Sector: unit vector in the XZ plane (x, z) the sector is centered on
	float direction_x = 1.f;
	float direction_z = 0.f;
	// Sector: angle between the direction and either side of the sector, in (0, PI]. PI gives a full disc.
	float half_angle = 3.14159265358979f;
	// Sector: vertical band in instancer-local Y, inclusive
	float min_y = 0.f;
	float max_y = 0.f;
	// Items the volume applies to. Empty means all items.
	StdVector<int> item_ids;

	bool is_valid() const;
	// Boundaries are included
	bool contains(const Vector3f p) const;
	// Conservative bounds
	Box3f get_bounds() const;
	bool applies_to_item(const int item_id) const;
};

class InstancerExclusionIndex {
public:
	// A volume covering more LOD0 cells than this is rejected
	static constexpr unsigned int MAX_CELLS_PER_VOLUME = 4096;

	enum SetResult { //
		SET_OK,
		SET_INVALID,
		SET_TOO_LARGE
	};

	struct FilterStats {
		// Number of transforms removed
		unsigned int removed = 0;
		// Number of point-in-volume tests performed
		unsigned int tests = 0;
	};

	// Size of a LOD0 render block, in local units
	void set_cell_size(const int size);
	int get_cell_size() const;

	// Adds a volume or replaces the one using the same key. If it returns something else than `SET_OK`, the state
	// has not changed.
	SetResult set_volume(const int64_t key, const InstancerExclusionVolume &volume);
	bool remove_volume(const int64_t key);
	void clear();

	size_t get_volume_count() const;
	bool has_volume(const int64_t key) const;
	// Appends copies of all volumes
	void get_all_volumes(StdVector<InstancerExclusionVolume> &out) const;
	// Returns null if there is no such volume. The pointer is invalidated by the next change.
	const InstancerExclusionVolume *get_volume(const int64_t key) const;
	// Returns false if there is no such volume
	bool get_volume_bounds(const int64_t key, Box3f &out_bounds) const;

	// Appends the keys of volumes whose bounds intersect the given block. Keys are unique but unordered.
	void get_volumes_intersecting_block(
			const Vector3i block_position,
			const int lod_index,
			StdVector<int64_t> &out_keys
	) const;

	// Same as above, restricted to volumes that apply to the item.
	void get_volumes_for_block_and_item(
			const Vector3i block_position,
			const int lod_index,
			const int item_id,
			StdVector<int64_t> &out_keys
	) const;

	// Removes, in place and preserving the order of the others, the transforms whose origin (relative to the block)
	// is inside a volume applying to the item.
	FilterStats filter_transforms(
			const int item_id,
			const Vector3i block_position,
			const int lod_index,
			StdVector<Transform3f> &transforms
	) const;

	// Same, for positions that are already in instancer-local space. Fills `out_removed_indices` with the ascending
	// indices of positions that are inside a volume.
	FilterStats find_excluded_positions(
			const int item_id,
			const Vector3i block_position,
			const int lod_index,
			Span<const Vector3f> local_positions,
			StdVector<uint32_t> &out_removed_indices
	) const;

	// Box of a block in local space
	static Box3f get_block_box(const Vector3i block_position, const int lod_index, const int cell_size);
	// Closed boxes (touching counts as intersecting)
	static bool intersects(const Box3f &a, const Box3f &b);

	// For tests
	size_t get_indexed_cell_count() const;
	bool is_cell_index_consistent() const;

private:
	struct Entry {
		InstancerExclusionVolume volume;
		// Cached, since computing it can involve trigonometry
		Box3f bounds;
	};

	// Range of LOD0 cells covered by some bounds, both ends inclusive
	struct CellRange {
		Vector3i min;
		Vector3i max;
	};

	// Returns false if the range is too large to be indexed
	bool get_cell_range(const Box3f &bounds, CellRange &out_range) const;
	void add_to_cells(const int64_t key, const CellRange &range);
	void remove_from_cells(const int64_t key, const CellRange &range);
	void rebuild_cells();
	void collect_entries_for_block(
			const Vector3i block_position,
			const int lod_index,
			const int item_id,
			const bool filter_by_item,
			StdVector<const Entry *> &out_entries,
			StdVector<int64_t> *out_keys
	) const;

	StdUnorderedMap<int64_t, Entry> _volumes;
	StdUnorderedMap<Vector3i, StdVector<int64_t>> _cells;
	int _cell_size = 16;
};

// Work to do on a block when volumes change
enum InstancerExclusionRefreshAction : uint8_t { //
	// Filter the instances currently published
	EXCLUSION_REFRESH_REFILTER = 1,
	// Generate the block again (and filter the result). Needed to bring back instances.
	EXCLUSION_REFRESH_REGENERATE = 2
};

struct InstancerExclusionRefreshKey {
	int layer_id = 0;
	Vector3i block_position;
	int lod_index = 0;

	bool operator==(const InstancerExclusionRefreshKey &other) const {
		return layer_id == other.layer_id && block_position == other.block_position && lod_index == other.lod_index;
	}
};

struct InstancerExclusionRefreshKeyHasher {
	size_t operator()(const InstancerExclusionRefreshKey &k) const;
};

struct InstancerExclusionRefreshEntry {
	InstancerExclusionRefreshKey key;
	InstancerExclusionRefreshAction action = EXCLUSION_REFRESH_REFILTER;
};

// Deduplicated first-in-first-out queue of blocks to refresh
class InstancerExclusionRefreshQueue {
public:
	// Queues a block. If it is already queued, it keeps its position, and its action becomes `REGENERATE` if either
	// is.
	void push(const InstancerExclusionRefreshKey &key, const InstancerExclusionRefreshAction action);

	// Replaces the content of `out` with up to `max_count` entries, oldest first, and removes them from the queue.
	void pop_batch(const unsigned int max_count, StdVector<InstancerExclusionRefreshEntry> &out);

	size_t size() const;
	void clear();

	// Tells what a block located in `block_box` needs when a volume changes from `old_bounds` (null if it didn't exist)
	// to `new_bounds` (null if it is removed). Returns false if the block is unaffected.
	// Instances that were removed by the old volume can only be restored by generating the block again, so any block
	// the old bounds touched is regenerated. Others only need filtering.
	static bool get_action_for_volume_change(
			const Box3f *old_bounds,
			const Box3f *new_bounds,
			const Box3f &block_box,
			InstancerExclusionRefreshAction &out_action
	);

private:
	StdVector<InstancerExclusionRefreshKey> _order;
	size_t _head = 0;
	StdUnorderedMap<InstancerExclusionRefreshKey, InstancerExclusionRefreshAction, InstancerExclusionRefreshKeyHasher>
			_actions;
};

// Results of asynchronous generation can come back after the block was asked to generate again. Only the result of
// the latest request may be published.
inline bool should_publish_instancer_result(const uint32_t block_request_id, const uint32_t result_request_id) {
	return block_request_id == result_request_id;
}

} // namespace zylann::voxel

#endif // VOXEL_INSTANCER_EXCLUSION_INDEX_H
