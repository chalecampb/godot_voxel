#include "test_instancer_exclusion.h"
#ifdef VOXEL_ENABLE_INSTANCER
#include "../../terrain/instancing/instancer_exclusion_index.h"
#include "../../util/testing/test_macros.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace zylann::voxel::tests {

namespace {

constexpr float PI_F = 3.14159265358979f;

InstancerExclusionVolume make_sphere(const Vector3f center, const float radius) {
	InstancerExclusionVolume v;
	v.shape = InstancerExclusionVolume::SHAPE_SPHERE;
	v.center = center;
	v.radius = radius;
	return v;
}

InstancerExclusionVolume make_box(const Vector3f center, const Vector3f half_extents, const float yaw) {
	InstancerExclusionVolume v;
	v.shape = InstancerExclusionVolume::SHAPE_BOX;
	v.center = center;
	v.half_extents = half_extents;
	v.yaw = yaw;
	return v;
}

InstancerExclusionVolume make_sector(
		const Vector3f center,
		const float radius,
		const float direction_x,
		const float direction_z,
		const float half_angle,
		const float min_y,
		const float max_y
) {
	InstancerExclusionVolume v;
	v.shape = InstancerExclusionVolume::SHAPE_VERTICAL_SECTOR;
	v.center = center;
	v.radius = radius;
	v.direction_x = direction_x;
	v.direction_z = direction_z;
	v.half_angle = half_angle;
	v.min_y = min_y;
	v.max_y = max_y;
	return v;
}

StdVector<int64_t> sorted(StdVector<int64_t> keys) {
	std::sort(keys.begin(), keys.end());
	return keys;
}

bool same_keys(StdVector<int64_t> a, StdVector<int64_t> b) {
	a = sorted(a);
	b = sorted(b);
	if (a.size() != b.size()) {
		return false;
	}
	for (size_t i = 0; i < a.size(); ++i) {
		if (a[i] != b[i]) {
			return false;
		}
	}
	return true;
}

// Brute-force reference for block queries
StdVector<int64_t> brute_force_block_query(
		const StdVector<std::pair<int64_t, InstancerExclusionVolume>> &volumes,
		const Vector3i block_position,
		const int lod_index,
		const int cell_size
) {
	const Box3f block_box = InstancerExclusionIndex::get_block_box(block_position, lod_index, cell_size);
	StdVector<int64_t> keys;
	for (const std::pair<int64_t, InstancerExclusionVolume> &p : volumes) {
		if (InstancerExclusionIndex::intersects(p.second.get_bounds(), block_box)) {
			keys.push_back(p.first);
		}
	}
	return keys;
}

} // namespace

// Requirements covered by the exclusion volume membership rules: boundaries are included, shapes are exact, and item
// filters restrict where a volume applies.
void test_instancer_exclusion_membership() {
	// Sphere
	{
		const InstancerExclusionVolume v = make_sphere(Vector3f(1, 2, 3), 2.f);
		ZN_TEST_ASSERT(v.is_valid());
		ZN_TEST_ASSERT(v.contains(Vector3f(1, 2, 3)));
		// Boundary is included
		ZN_TEST_ASSERT(v.contains(Vector3f(3, 2, 3)));
		ZN_TEST_ASSERT(v.contains(Vector3f(-1, 2, 3)));
		ZN_TEST_ASSERT(v.contains(Vector3f(1, 2, 5)));
		ZN_TEST_ASSERT(v.contains(Vector3f(1, 0, 3)));
		ZN_TEST_ASSERT(!v.contains(Vector3f(3.01f, 2, 3)));
		ZN_TEST_ASSERT(!v.contains(Vector3f(1, 2, 5.01f)));
		// Inside the bounding box but outside the sphere
		ZN_TEST_ASSERT(!v.contains(Vector3f(2.5f, 3.5f, 3)));
		ZN_TEST_ASSERT(!v.contains(Vector3f(100, 2, 3)));
	}

	// Axis-aligned box
	{
		const InstancerExclusionVolume v = make_box(Vector3f(0, 0, 0), Vector3f(2, 1, 3), 0.f);
		ZN_TEST_ASSERT(v.is_valid());
		ZN_TEST_ASSERT(v.contains(Vector3f(0, 0, 0)));
		ZN_TEST_ASSERT(v.contains(Vector3f(2, 1, 3)));
		ZN_TEST_ASSERT(v.contains(Vector3f(-2, -1, -3)));
		ZN_TEST_ASSERT(!v.contains(Vector3f(2.001f, 0, 0)));
		ZN_TEST_ASSERT(!v.contains(Vector3f(0, 1.001f, 0)));
		ZN_TEST_ASSERT(!v.contains(Vector3f(0, 0, 3.001f)));
		ZN_TEST_ASSERT(!v.contains(Vector3f(0, 0, -3.001f)));
	}

	// Rotated box. Yaw follows `Basis(Vector3.UP, yaw)`: local +X maps to (cos, 0, -sin) in the parent space.
	{
		const float yaw = 0.7f;
		const float c = std::cos(yaw);
		const float s = std::sin(yaw);
		const InstancerExclusionVolume v = make_box(Vector3f(5, 0, 5), Vector3f(2, 1, 3), yaw);
		ZN_TEST_ASSERT(v.is_valid());

		const auto to_parent = [&](const float lx, const float ly, const float lz) {
			return Vector3f(5.f + lx * c + lz * s, ly, 5.f - lx * s + lz * c);
		};

		ZN_TEST_ASSERT(v.contains(Vector3f(5, 0, 5)));
		ZN_TEST_ASSERT(v.contains(to_parent(1.99f, 0.99f, 2.99f)));
		ZN_TEST_ASSERT(v.contains(to_parent(-1.99f, -0.99f, -2.99f)));
		ZN_TEST_ASSERT(!v.contains(to_parent(2.01f, 0, 0)));
		ZN_TEST_ASSERT(!v.contains(to_parent(-2.01f, 0, 0)));
		ZN_TEST_ASSERT(!v.contains(to_parent(0, 0, 3.01f)));
		ZN_TEST_ASSERT(!v.contains(to_parent(0, 1.01f, 0)));
		// Inside the rotated box, outside the same box without rotation
		ZN_TEST_ASSERT(v.contains(to_parent(1.9f, 0, 2.9f)));
		ZN_TEST_ASSERT(!make_box(Vector3f(5, 0, 5), Vector3f(2, 1, 3), 0.f).contains(to_parent(1.9f, 0, 2.9f)));
		// Inside the box without rotation, outside the rotated box
		ZN_TEST_ASSERT(make_box(Vector3f(5, 0, 5), Vector3f(2, 1, 3), 0.f).contains(Vector3f(6.9f, 0, 7.9f)));
		ZN_TEST_ASSERT(!v.contains(Vector3f(6.9f, 0, 7.9f)));

		// Bounds contain every corner and are not larger than needed
		const Box3f bounds = v.get_bounds();
		Vector3f min_corner(1e9f, 1e9f, 1e9f);
		Vector3f max_corner(-1e9f, -1e9f, -1e9f);
		for (int i = 0; i < 8; ++i) {
			const Vector3f p = to_parent((i & 1) ? 2.f : -2.f, (i & 2) ? 1.f : -1.f, (i & 4) ? 3.f : -3.f);
			ZN_TEST_ASSERT(bounds.min.x <= p.x + 1e-4f && p.x <= bounds.max.x + 1e-4f);
			ZN_TEST_ASSERT(bounds.min.y <= p.y + 1e-4f && p.y <= bounds.max.y + 1e-4f);
			ZN_TEST_ASSERT(bounds.min.z <= p.z + 1e-4f && p.z <= bounds.max.z + 1e-4f);
			min_corner.x = std::min(min_corner.x, p.x);
			min_corner.z = std::min(min_corner.z, p.z);
			max_corner.x = std::max(max_corner.x, p.x);
			max_corner.z = std::max(max_corner.z, p.z);
		}
		ZN_TEST_ASSERT(std::abs(bounds.min.x - min_corner.x) < 1e-3f);
		ZN_TEST_ASSERT(std::abs(bounds.max.x - max_corner.x) < 1e-3f);
		ZN_TEST_ASSERT(std::abs(bounds.min.z - min_corner.z) < 1e-3f);
		ZN_TEST_ASSERT(std::abs(bounds.max.z - max_corner.z) < 1e-3f);
		ZN_TEST_ASSERT(bounds.min.y == -1.f && bounds.max.y == 1.f);
	}

	// Sector
	{
		const Vector3f center(10, 5, 10);
		const InstancerExclusionVolume v = make_sector(center, 4.f, 1.f, 0.f, PI_F / 4.f, 4.f, 6.f);
		ZN_TEST_ASSERT(v.is_valid());

		const auto at_angle = [&](const float degrees, const float distance, const float y) {
			const float a = degrees * PI_F / 180.f;
			return Vector3f(center.x + distance * std::cos(a), y, center.z + distance * std::sin(a));
		};

		ZN_TEST_ASSERT(v.contains(center));
		ZN_TEST_ASSERT(v.contains(Vector3f(12, 5, 10)));
		// Radius boundary
		ZN_TEST_ASSERT(v.contains(Vector3f(14, 5, 10)));
		ZN_TEST_ASSERT(!v.contains(Vector3f(14.01f, 5, 10)));
		// Angle boundary, either side
		ZN_TEST_ASSERT(v.contains(at_angle(44.f, 2.f, 5.f)));
		ZN_TEST_ASSERT(v.contains(at_angle(-44.f, 2.f, 5.f)));
		ZN_TEST_ASSERT(!v.contains(at_angle(46.f, 2.f, 5.f)));
		ZN_TEST_ASSERT(!v.contains(at_angle(-46.f, 2.f, 5.f)));
		ZN_TEST_ASSERT(!v.contains(Vector3f(8, 5, 10)));
		// Vertical band, inclusive
		ZN_TEST_ASSERT(v.contains(Vector3f(12, 4, 10)));
		ZN_TEST_ASSERT(v.contains(Vector3f(12, 6, 10)));
		ZN_TEST_ASSERT(!v.contains(Vector3f(12, 3.999f, 10)));
		ZN_TEST_ASSERT(!v.contains(Vector3f(12, 6.001f, 10)));

		// Another direction
		const InstancerExclusionVolume vz = make_sector(center, 4.f, 0.f, 1.f, PI_F / 4.f, 4.f, 6.f);
		ZN_TEST_ASSERT(vz.contains(Vector3f(10, 5, 12)));
		ZN_TEST_ASSERT(!vz.contains(Vector3f(12, 5, 10)));

		// Full circle
		const InstancerExclusionVolume full = make_sector(center, 4.f, 1.f, 0.f, PI_F, 4.f, 6.f);
		ZN_TEST_ASSERT(full.is_valid());
		for (int degrees = 0; degrees < 360; degrees += 15) {
			ZN_TEST_ASSERT(full.contains(at_angle(float(degrees), 3.9f, 5.f)));
			ZN_TEST_ASSERT(!full.contains(at_angle(float(degrees), 4.1f, 5.f)));
		}
		ZN_TEST_ASSERT(full.contains(Vector3f(8, 5, 10)));
		ZN_TEST_ASSERT(!full.contains(Vector3f(10, 7, 10)));

		// Bounds contain the shape
		const Box3f bounds = v.get_bounds();
		ZN_TEST_ASSERT(bounds.min.y <= 4.f && bounds.max.y >= 6.f);
		ZN_TEST_ASSERT(bounds.min.x <= 10.f && bounds.max.x >= 14.f);
		ZN_TEST_ASSERT(bounds.min.z <= 10.f - 4.f * std::sin(PI_F / 4.f) && bounds.max.z >= 10.f + 4.f * 0.7f);
	}

	// Item filter
	{
		InstancerExclusionVolume v = make_sphere(Vector3f(), 1.f);
		ZN_TEST_ASSERT(v.applies_to_item(0));
		ZN_TEST_ASSERT(v.applies_to_item(7));
		v.item_ids.push_back(3);
		v.item_ids.push_back(5);
		ZN_TEST_ASSERT(v.is_valid());
		ZN_TEST_ASSERT(v.applies_to_item(3));
		ZN_TEST_ASSERT(v.applies_to_item(5));
		ZN_TEST_ASSERT(!v.applies_to_item(4));
		ZN_TEST_ASSERT(!v.applies_to_item(0));
	}

	// Validity
	{
		const float nan = std::numeric_limits<float>::quiet_NaN();
		const float inf = std::numeric_limits<float>::infinity();

		ZN_TEST_ASSERT(make_sphere(Vector3f(), 1.f).is_valid());
		ZN_TEST_ASSERT(!make_sphere(Vector3f(), 0.f).is_valid());
		ZN_TEST_ASSERT(!make_sphere(Vector3f(), -1.f).is_valid());
		ZN_TEST_ASSERT(!make_sphere(Vector3f(), nan).is_valid());
		ZN_TEST_ASSERT(!make_sphere(Vector3f(), inf).is_valid());
		ZN_TEST_ASSERT(!make_sphere(Vector3f(nan, 0, 0), 1.f).is_valid());
		ZN_TEST_ASSERT(!make_sphere(Vector3f(0, inf, 0), 1.f).is_valid());

		ZN_TEST_ASSERT(make_box(Vector3f(), Vector3f(1, 1, 1), 0.f).is_valid());
		ZN_TEST_ASSERT(!make_box(Vector3f(), Vector3f(0, 1, 1), 0.f).is_valid());
		ZN_TEST_ASSERT(!make_box(Vector3f(), Vector3f(1, -1, 1), 0.f).is_valid());
		ZN_TEST_ASSERT(!make_box(Vector3f(), Vector3f(1, 1, nan), 0.f).is_valid());
		ZN_TEST_ASSERT(!make_box(Vector3f(), Vector3f(1, 1, 1), nan).is_valid());

		const Vector3f c;
		ZN_TEST_ASSERT(make_sector(c, 1.f, 1.f, 0.f, 1.f, 0.f, 1.f).is_valid());
		// Min and max may be equal
		ZN_TEST_ASSERT(make_sector(c, 1.f, 1.f, 0.f, 1.f, 2.f, 2.f).is_valid());
		ZN_TEST_ASSERT(!make_sector(c, 1.f, 1.f, 0.f, 1.f, 2.f, 1.f).is_valid());
		ZN_TEST_ASSERT(!make_sector(c, 0.f, 1.f, 0.f, 1.f, 0.f, 1.f).is_valid());
		ZN_TEST_ASSERT(!make_sector(c, 1.f, 1.f, 0.f, 0.f, 0.f, 1.f).is_valid());
		ZN_TEST_ASSERT(!make_sector(c, 1.f, 1.f, 0.f, -0.5f, 0.f, 1.f).is_valid());
		ZN_TEST_ASSERT(!make_sector(c, 1.f, 1.f, 0.f, PI_F + 0.01f, 0.f, 1.f).is_valid());
		ZN_TEST_ASSERT(!make_sector(c, 1.f, 1.f, 0.f, nan, 0.f, 1.f).is_valid());
		// Direction must be normalized
		ZN_TEST_ASSERT(!make_sector(c, 1.f, 0.f, 0.f, 1.f, 0.f, 1.f).is_valid());
		ZN_TEST_ASSERT(!make_sector(c, 1.f, 2.f, 0.f, 1.f, 0.f, 1.f).is_valid());
		ZN_TEST_ASSERT(!make_sector(c, 1.f, nan, 0.f, 1.f, 0.f, 1.f).is_valid());
		ZN_TEST_ASSERT(make_sector(c, 1.f, 0.6f, 0.8f, 1.f, 0.f, 1.f).is_valid());

		InstancerExclusionVolume with_negative_item = make_sphere(Vector3f(), 1.f);
		with_negative_item.item_ids.push_back(-1);
		ZN_TEST_ASSERT(!with_negative_item.is_valid());
	}
}

void test_instancer_exclusion_index_cells() {
	InstancerExclusionIndex index;
	index.set_cell_size(16);

	const int64_t key_a = 10;
	const int64_t key_b = -7;

	// Add
	ZN_TEST_ASSERT(index.set_volume(key_a, make_sphere(Vector3f(8, 8, 8), 4.f)) == InstancerExclusionIndex::SET_OK);
	ZN_TEST_ASSERT(
			index.set_volume(key_b, make_box(Vector3f(16, 8, 8), Vector3f(4, 4, 4), 0.f)) ==
			InstancerExclusionIndex::SET_OK
	);
	ZN_TEST_ASSERT(index.get_volume_count() == 2);
	ZN_TEST_ASSERT(index.has_volume(key_a));
	ZN_TEST_ASSERT(index.has_volume(key_b));
	// A covers one cell, B covers two
	ZN_TEST_ASSERT(index.get_indexed_cell_count() == 3);
	ZN_TEST_ASSERT(index.is_cell_index_consistent());

	{
		Box3f bounds;
		ZN_TEST_ASSERT(index.get_volume_bounds(key_b, bounds));
		ZN_TEST_ASSERT(bounds.min.x == 12.f && bounds.max.x == 20.f);
		ZN_TEST_ASSERT(!index.get_volume_bounds(12345, bounds));
	}

	StdVector<int64_t> keys;

	// Block queries return exactly the keys whose bounds intersect the block
	index.get_volumes_intersecting_block(Vector3i(0, 0, 0), 0, keys);
	ZN_TEST_ASSERT(same_keys(keys, { key_a, key_b }));

	keys.clear();
	index.get_volumes_intersecting_block(Vector3i(1, 0, 0), 0, keys);
	ZN_TEST_ASSERT(same_keys(keys, { key_b }));

	keys.clear();
	index.get_volumes_intersecting_block(Vector3i(2, 0, 0), 0, keys);
	ZN_TEST_ASSERT(keys.size() == 0);

	keys.clear();
	index.get_volumes_intersecting_block(Vector3i(-1, 0, 0), 0, keys);
	ZN_TEST_ASSERT(keys.size() == 0);

	keys.clear();
	index.get_volumes_intersecting_block(Vector3i(0, 1, 0), 0, keys);
	ZN_TEST_ASSERT(keys.size() == 0);

	// LOD1 blocks are twice as large
	keys.clear();
	index.get_volumes_intersecting_block(Vector3i(0, 0, 0), 1, keys);
	ZN_TEST_ASSERT(same_keys(keys, { key_a, key_b }));

	keys.clear();
	index.get_volumes_intersecting_block(Vector3i(1, 0, 0), 1, keys);
	ZN_TEST_ASSERT(keys.size() == 0);

	// Replace moves the volume in the cell index
	ZN_TEST_ASSERT(index.set_volume(key_a, make_sphere(Vector3f(40, 8, 8), 4.f)) == InstancerExclusionIndex::SET_OK);
	ZN_TEST_ASSERT(index.get_volume_count() == 2);
	ZN_TEST_ASSERT(index.get_indexed_cell_count() == 3);
	ZN_TEST_ASSERT(index.is_cell_index_consistent());

	keys.clear();
	index.get_volumes_intersecting_block(Vector3i(0, 0, 0), 0, keys);
	ZN_TEST_ASSERT(same_keys(keys, { key_b }));
	keys.clear();
	index.get_volumes_intersecting_block(Vector3i(2, 0, 0), 0, keys);
	ZN_TEST_ASSERT(same_keys(keys, { key_a }));
	keys.clear();
	index.get_volumes_intersecting_block(Vector3i(1, 0, 0), 1, keys);
	ZN_TEST_ASSERT(same_keys(keys, { key_a }));

	// Item filter on block queries
	{
		InstancerExclusionVolume only_item_2 = make_sphere(Vector3f(40, 8, 8), 4.f);
		only_item_2.item_ids.push_back(2);
		ZN_TEST_ASSERT(index.set_volume(key_a, only_item_2) == InstancerExclusionIndex::SET_OK);

		keys.clear();
		index.get_volumes_for_block_and_item(Vector3i(2, 0, 0), 0, 2, keys);
		ZN_TEST_ASSERT(same_keys(keys, { key_a }));
		keys.clear();
		index.get_volumes_for_block_and_item(Vector3i(2, 0, 0), 0, 3, keys);
		ZN_TEST_ASSERT(keys.size() == 0);
	}

	// Remove
	ZN_TEST_ASSERT(index.remove_volume(key_b));
	ZN_TEST_ASSERT(!index.remove_volume(key_b));
	ZN_TEST_ASSERT(index.get_volume_count() == 1);
	ZN_TEST_ASSERT(index.get_indexed_cell_count() == 1);
	ZN_TEST_ASSERT(index.is_cell_index_consistent());
	keys.clear();
	index.get_volumes_intersecting_block(Vector3i(0, 0, 0), 0, keys);
	ZN_TEST_ASSERT(keys.size() == 0);

	// Clear
	index.clear();
	ZN_TEST_ASSERT(index.get_volume_count() == 0);
	ZN_TEST_ASSERT(index.get_indexed_cell_count() == 0);
	ZN_TEST_ASSERT(index.is_cell_index_consistent());

	// Rejections leave the state unchanged
	{
		const InstancerExclusionVolume original = make_sphere(Vector3f(8, 8, 8), 4.f);
		ZN_TEST_ASSERT(index.set_volume(key_a, original) == InstancerExclusionIndex::SET_OK);

		// Invalid
		ZN_TEST_ASSERT(index.set_volume(key_a, make_sphere(Vector3f(), -1.f)) == InstancerExclusionIndex::SET_INVALID);
		ZN_TEST_ASSERT(index.set_volume(key_b, make_sphere(Vector3f(), 0.f)) == InstancerExclusionIndex::SET_INVALID);

		// Too many cells (51*51*51 > 4096)
		ZN_TEST_ASSERT(
				index.set_volume(key_a, make_sphere(Vector3f(8, 8, 8), 400.f)) == InstancerExclusionIndex::SET_TOO_LARGE
		);
		ZN_TEST_ASSERT(
				index.set_volume(key_b, make_sphere(Vector3f(8, 8, 8), 400.f)) == InstancerExclusionIndex::SET_TOO_LARGE
		);

		ZN_TEST_ASSERT(index.get_volume_count() == 1);
		ZN_TEST_ASSERT(!index.has_volume(key_b));
		ZN_TEST_ASSERT(index.get_indexed_cell_count() == 1);
		ZN_TEST_ASSERT(index.is_cell_index_consistent());
		Box3f bounds;
		ZN_TEST_ASSERT(index.get_volume_bounds(key_a, bounds));
		ZN_TEST_ASSERT(bounds.min.x == 4.f && bounds.max.x == 12.f);

		// Exactly 4096 cells is accepted (16 cells along each axis), one more along an axis is not
		const InstancerExclusionVolume exact = make_box(Vector3f(128, 128, 128), Vector3f(127.5f, 127.5f, 127.5f), 0.f);
		ZN_TEST_ASSERT(index.set_volume(key_b, exact) == InstancerExclusionIndex::SET_OK);
		ZN_TEST_ASSERT(index.get_indexed_cell_count() == 1 + 4096);
		ZN_TEST_ASSERT(index.is_cell_index_consistent());

		const InstancerExclusionVolume one_more =
				make_box(Vector3f(128.5f, 128, 128), Vector3f(128.f, 127.5f, 127.5f), 0.f);
		ZN_TEST_ASSERT(index.set_volume(key_b, one_more) == InstancerExclusionIndex::SET_TOO_LARGE);
		// The previous version of key_b is still there
		Box3f b2;
		ZN_TEST_ASSERT(index.get_volume_bounds(key_b, b2));
		ZN_TEST_ASSERT(b2.min.x == 0.5f && b2.max.x == 255.5f);
		ZN_TEST_ASSERT(index.get_indexed_cell_count() == 1 + 4096);
		ZN_TEST_ASSERT(index.is_cell_index_consistent());
	}

	// Queries agree with a brute-force check, whatever the strategy used to answer them
	{
		InstancerExclusionIndex many;
		many.set_cell_size(16);
		StdVector<std::pair<int64_t, InstancerExclusionVolume>> volumes;
		for (int i = 0; i < 40; ++i) {
			const float x = float((i * 37) % 200) - 60.f;
			const float y = float((i * 53) % 90) - 20.f;
			const float z = float((i * 71) % 220) - 80.f;
			InstancerExclusionVolume v = (i % 3 == 0) ? make_sphere(Vector3f(x, y, z), 3.f + float(i % 5))
													  : make_box(Vector3f(x, y, z), Vector3f(4, 3, 5), 0.1f * i);
			ZN_TEST_ASSERT(many.set_volume(i, v) == InstancerExclusionIndex::SET_OK);
			volumes.push_back({ i, v });
		}
		ZN_TEST_ASSERT(many.is_cell_index_consistent());

		for (int lod = 0; lod < 4; ++lod) {
			const int extent = 8 >> lod;
			for (int bz = -extent; bz <= extent; ++bz) {
				for (int by = -1; by <= 1 + extent / 2; ++by) {
					for (int bx = -extent; bx <= extent; ++bx) {
						const Vector3i pos(bx, by, bz);
						StdVector<int64_t> found;
						many.get_volumes_intersecting_block(pos, lod, found);
						ZN_TEST_ASSERT(same_keys(found, brute_force_block_query(volumes, pos, lod, 16)));
					}
				}
			}
		}
	}
}

void test_instancer_exclusion_filter_preserves_order() {
	InstancerExclusionIndex index;
	index.set_cell_size(16);

	// Block (1,0,0) at LOD0 spans x in [16, 32]. Its origin is (16,0,0).
	// Volume 1 applies to every item, volume 2 only to item 4.
	ZN_TEST_ASSERT(index.set_volume(1, make_sphere(Vector3f(20, 0, 8), 2.f)) == InstancerExclusionIndex::SET_OK);
	InstancerExclusionVolume only_item_4 = make_box(Vector3f(28, 0, 8), Vector3f(1, 5, 1), 0.f);
	only_item_4.item_ids.push_back(4);
	ZN_TEST_ASSERT(index.set_volume(2, only_item_4) == InstancerExclusionIndex::SET_OK);

	const auto make_transforms = [](StdVector<Transform3f> &out) {
		out.clear();
		// Local origins (relative to the block)
		const float xs[] = {
			0.5f, // 0: outside
			4.f, // 1: in sphere (world x=20, center)
			6.f, // 2: sphere boundary (world x=22), included
			6.5f, // 3: outside sphere
			12.f, // 4: box boundary (world x=28 center)
			11.f, // 5: box edge x=27, included
			13.01f, // 6: just outside the box
			15.f // 7: outside
		};
		for (const float x : xs) {
			Transform3f t;
			t.origin = Vector3f(x, 0.f, 8.f);
			out.push_back(t);
		}
	};

	StdVector<Transform3f> transforms;

	// Item 4: both volumes apply
	make_transforms(transforms);
	InstancerExclusionIndex::FilterStats stats = index.filter_transforms(4, Vector3i(1, 0, 0), 0, transforms);
	ZN_TEST_ASSERT(stats.removed == 4);
	ZN_TEST_ASSERT(stats.tests > 0);
	// Survivors keep the order they had
	ZN_TEST_ASSERT(transforms.size() == 4);
	ZN_TEST_ASSERT(transforms[0].origin.x == 0.5f);
	ZN_TEST_ASSERT(transforms[1].origin.x == 6.5f);
	ZN_TEST_ASSERT(transforms[2].origin.x == 13.01f);
	ZN_TEST_ASSERT(transforms[3].origin.x == 15.f);

	// Another item: only the first volume applies
	make_transforms(transforms);
	stats = index.filter_transforms(9, Vector3i(1, 0, 0), 0, transforms);
	ZN_TEST_ASSERT(stats.removed == 2);
	ZN_TEST_ASSERT(transforms.size() == 6);
	ZN_TEST_ASSERT(transforms[0].origin.x == 0.5f);
	ZN_TEST_ASSERT(transforms[1].origin.x == 6.5f);
	ZN_TEST_ASSERT(transforms[2].origin.x == 12.f);
	ZN_TEST_ASSERT(transforms[3].origin.x == 11.f);
	ZN_TEST_ASSERT(transforms[4].origin.x == 13.01f);
	ZN_TEST_ASSERT(transforms[5].origin.x == 15.f);

	// A block no volume touches costs nothing and keeps everything
	make_transforms(transforms);
	stats = index.filter_transforms(4, Vector3i(5, 0, 0), 0, transforms);
	ZN_TEST_ASSERT(stats.removed == 0);
	ZN_TEST_ASSERT(stats.tests == 0);
	ZN_TEST_ASSERT(transforms.size() == 8);

	// The same positions in a LOD1 block (1,0,0) are located at x >= 32, where nothing is excluded
	make_transforms(transforms);
	stats = index.filter_transforms(4, Vector3i(1, 0, 0), 1, transforms);
	ZN_TEST_ASSERT(stats.removed == 0);
	ZN_TEST_ASSERT(transforms.size() == 8);
	// In the LOD1 block at the origin they are located at x < 16, also outside of every volume. Volumes are within
	// reach of the block though, so they get tested.
	make_transforms(transforms);
	stats = index.filter_transforms(4, Vector3i(0, 0, 0), 1, transforms);
	ZN_TEST_ASSERT(stats.removed == 0);
	ZN_TEST_ASSERT(stats.tests > 0);
	ZN_TEST_ASSERT(transforms.size() == 8);

	// Position-based variant reports the ascending indices to remove
	{
		const Vector3f positions[] = { Vector3f(20, 0, 8), Vector3f(0, 0, 0), Vector3f(28, 0, 8), Vector3f(22, 0, 8) };
		StdVector<uint32_t> removed;
		stats = index.find_excluded_positions(4, Vector3i(1, 0, 0), 0, Span<const Vector3f>(positions, 4), removed);
		ZN_TEST_ASSERT(removed.size() == 3);
		ZN_TEST_ASSERT(removed[0] == 0 && removed[1] == 2 && removed[2] == 3);
		ZN_TEST_ASSERT(stats.removed == 3);
	}

	// Empty input
	{
		StdVector<Transform3f> empty;
		stats = index.filter_transforms(4, Vector3i(1, 0, 0), 0, empty);
		ZN_TEST_ASSERT(stats.removed == 0);
		ZN_TEST_ASSERT(empty.size() == 0);
	}
}

void test_instancer_exclusion_refresh_queue() {
	using Key = InstancerExclusionRefreshKey;
	const auto key = [](const int layer, const Vector3i pos, const int lod) {
		Key k;
		k.layer_id = layer;
		k.block_position = pos;
		k.lod_index = lod;
		return k;
	};

	// Volume change classification
	{
		const Box3f block_inside = InstancerExclusionIndex::get_block_box(Vector3i(0, 0, 0), 0, 16);
		const Box3f block_outside = InstancerExclusionIndex::get_block_box(Vector3i(5, 0, 0), 0, 16);
		const Box3f bounds_a = Box3f::from_min_max(Vector3f(2, 2, 2), Vector3f(6, 6, 6));
		const Box3f bounds_b = Box3f::from_min_max(Vector3f(82, 2, 2), Vector3f(86, 6, 6));
		InstancerExclusionRefreshAction action;

		// Add
		ZN_TEST_ASSERT(
				InstancerExclusionRefreshQueue::get_action_for_volume_change(nullptr, &bounds_a, block_inside, action)
		);
		ZN_TEST_ASSERT(action == EXCLUSION_REFRESH_REFILTER);
		ZN_TEST_ASSERT(
				!InstancerExclusionRefreshQueue::get_action_for_volume_change(nullptr, &bounds_a, block_outside, action)
		);

		// Remove
		ZN_TEST_ASSERT(
				InstancerExclusionRefreshQueue::get_action_for_volume_change(&bounds_a, nullptr, block_inside, action)
		);
		ZN_TEST_ASSERT(action == EXCLUSION_REFRESH_REGENERATE);
		ZN_TEST_ASSERT(
				!InstancerExclusionRefreshQueue::get_action_for_volume_change(&bounds_a, nullptr, block_outside, action)
		);

		// Replace: old only -> regenerate, new only -> refilter
		ZN_TEST_ASSERT(
				InstancerExclusionRefreshQueue::get_action_for_volume_change(&bounds_a, &bounds_b, block_inside, action)
		);
		ZN_TEST_ASSERT(action == EXCLUSION_REFRESH_REGENERATE);
		ZN_TEST_ASSERT(InstancerExclusionRefreshQueue::get_action_for_volume_change(
				&bounds_a, &bounds_b, block_outside, action
		));
		ZN_TEST_ASSERT(action == EXCLUSION_REFRESH_REFILTER);
		// Replace where both touch the block: the new shape may uncover instances the old one removed
		const Box3f bounds_a2 = Box3f::from_min_max(Vector3f(3, 3, 3), Vector3f(5, 5, 5));
		ZN_TEST_ASSERT(InstancerExclusionRefreshQueue::get_action_for_volume_change(
				&bounds_a, &bounds_a2, block_inside, action
		));
		ZN_TEST_ASSERT(action == EXCLUSION_REFRESH_REGENERATE);
		// Neither touches it
		const Box3f block_far = InstancerExclusionIndex::get_block_box(Vector3i(20, 0, 0), 0, 16);
		ZN_TEST_ASSERT(
				!InstancerExclusionRefreshQueue::get_action_for_volume_change(&bounds_a, &bounds_b, block_far, action)
		);
	}

	InstancerExclusionRefreshQueue queue;
	StdVector<InstancerExclusionRefreshEntry> batch;

	ZN_TEST_ASSERT(queue.size() == 0);

	// Deduplication, first-in-first-out order, and regenerate dominance
	queue.push(key(1, Vector3i(0, 0, 0), 0), EXCLUSION_REFRESH_REFILTER);
	queue.push(key(1, Vector3i(1, 0, 0), 0), EXCLUSION_REFRESH_REFILTER);
	queue.push(key(1, Vector3i(0, 0, 0), 0), EXCLUSION_REFRESH_REGENERATE);
	queue.push(key(1, Vector3i(1, 0, 0), 0), EXCLUSION_REFRESH_REFILTER);
	ZN_TEST_ASSERT(queue.size() == 2);

	// Entries differing by layer, position or LOD are distinct
	queue.push(key(2, Vector3i(0, 0, 0), 0), EXCLUSION_REFRESH_REFILTER);
	queue.push(key(1, Vector3i(0, 0, 0), 1), EXCLUSION_REFRESH_REFILTER);
	ZN_TEST_ASSERT(queue.size() == 4);

	// Regenerate does not go back to refilter
	queue.push(key(1, Vector3i(0, 0, 0), 0), EXCLUSION_REFRESH_REFILTER);

	// Draining within a budget
	queue.pop_batch(3, batch);
	ZN_TEST_ASSERT(batch.size() == 3);
	ZN_TEST_ASSERT(batch[0].key == key(1, Vector3i(0, 0, 0), 0));
	ZN_TEST_ASSERT(batch[0].action == EXCLUSION_REFRESH_REGENERATE);
	ZN_TEST_ASSERT(batch[1].key == key(1, Vector3i(1, 0, 0), 0));
	ZN_TEST_ASSERT(batch[1].action == EXCLUSION_REFRESH_REFILTER);
	ZN_TEST_ASSERT(batch[2].key == key(2, Vector3i(0, 0, 0), 0));
	ZN_TEST_ASSERT(queue.size() == 1);

	queue.pop_batch(3, batch);
	ZN_TEST_ASSERT(batch.size() == 1);
	ZN_TEST_ASSERT(batch[0].key == key(1, Vector3i(0, 0, 0), 1));
	ZN_TEST_ASSERT(queue.size() == 0);

	queue.pop_batch(3, batch);
	ZN_TEST_ASSERT(batch.size() == 0);

	// A drained entry can be queued again
	queue.push(key(1, Vector3i(0, 0, 0), 0), EXCLUSION_REFRESH_REFILTER);
	ZN_TEST_ASSERT(queue.size() == 1);
	queue.pop_batch(1, batch);
	ZN_TEST_ASSERT(batch.size() == 1);
	ZN_TEST_ASSERT(batch[0].action == EXCLUSION_REFRESH_REFILTER);

	// A zero budget drains nothing
	queue.push(key(3, Vector3i(7, 7, 7), 2), EXCLUSION_REFRESH_REGENERATE);
	queue.pop_batch(0, batch);
	ZN_TEST_ASSERT(batch.size() == 0);
	ZN_TEST_ASSERT(queue.size() == 1);

	// Many entries drain in order, in several frames
	queue.clear();
	ZN_TEST_ASSERT(queue.size() == 0);
	for (int i = 0; i < 100; ++i) {
		queue.push(key(1, Vector3i(i, 0, 0), 0), EXCLUSION_REFRESH_REFILTER);
	}
	int expected_x = 0;
	unsigned int frames = 0;
	while (queue.size() > 0) {
		queue.pop_batch(16, batch);
		ZN_TEST_ASSERT(batch.size() <= 16);
		for (const InstancerExclusionRefreshEntry &e : batch) {
			ZN_TEST_ASSERT(e.key.block_position.x == expected_x);
			++expected_x;
		}
		++frames;
	}
	ZN_TEST_ASSERT(expected_x == 100);
	ZN_TEST_ASSERT(frames == 7);
}

void test_instancer_exclusion_stale_result_rejected() {
	// Requests get increasing identifiers. Only the result of the latest one is published.
	ZN_TEST_ASSERT(should_publish_instancer_result(5, 5));
	ZN_TEST_ASSERT(!should_publish_instancer_result(5, 4));
	ZN_TEST_ASSERT(!should_publish_instancer_result(5, 6));
	ZN_TEST_ASSERT(!should_publish_instancer_result(1, 0));
	// Wrap-around does not make an old identifier current
	ZN_TEST_ASSERT(!should_publish_instancer_result(0, 0xffffffffu));

	// Scenario: a block is loaded (request 1), then a volume change regenerates it (request 2) before the first result
	// came back. The first result is dropped even though it is for the same block, and the second one is filtered with
	// the volumes of the time of publication.
	InstancerExclusionIndex index;
	index.set_cell_size(16);

	uint32_t block_request_id = 1;
	const uint32_t load_result_id = block_request_id;

	// Volume added while the load is in flight
	ZN_TEST_ASSERT(index.set_volume(1, make_sphere(Vector3f(8, 0, 8), 3.f)) == InstancerExclusionIndex::SET_OK);
	block_request_id = 2;
	const uint32_t regenerate_result_id = block_request_id;

	ZN_TEST_ASSERT(!should_publish_instancer_result(block_request_id, load_result_id));
	ZN_TEST_ASSERT(should_publish_instancer_result(block_request_id, regenerate_result_id));

	StdVector<Transform3f> transforms;
	for (int i = 0; i < 4; ++i) {
		Transform3f t;
		t.origin = Vector3f(float(i) * 4.f, 0.f, 8.f);
		transforms.push_back(t);
	}
	// x = 0, 4, 8, 12: the sphere covers 5..11
	const InstancerExclusionIndex::FilterStats stats = index.filter_transforms(0, Vector3i(0, 0, 0), 0, transforms);
	ZN_TEST_ASSERT(stats.removed == 1);
	ZN_TEST_ASSERT(transforms.size() == 3);
	ZN_TEST_ASSERT(transforms[0].origin.x == 0.f);
	ZN_TEST_ASSERT(transforms[1].origin.x == 4.f);
	ZN_TEST_ASSERT(transforms[2].origin.x == 12.f);
}

} // namespace zylann::voxel::tests

#endif // VOXEL_ENABLE_INSTANCER
