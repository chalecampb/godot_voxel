#ifndef VOXEL_INSTANCER_EXCLUSION_VOLUME_H
#define VOXEL_INSTANCER_EXCLUSION_VOLUME_H

#include "../../util/godot/classes/ref_counted.h"
#include "../../util/godot/core/aabb.h"
#include "../../util/godot/core/class_db.h"
#include "../../util/godot/core/packed_arrays.h"
#include "../../util/godot/core/vector2.h"
#include "../../util/godot/core/vector3.h"
#include "instancer_exclusion_index.h"

namespace zylann::voxel {

// Region in which `VoxelInstancer` must not publish instances. Values are in the local space of the instancer.
// The instancer copies the volume when it is added, later changes have no effect on it.
class VoxelInstancerExclusionVolume : public RefCounted {
	GDCLASS(VoxelInstancerExclusionVolume, RefCounted)
public:
	enum Shape { //
		SHAPE_SPHERE = InstancerExclusionVolume::SHAPE_SPHERE,
		SHAPE_BOX = InstancerExclusionVolume::SHAPE_BOX,
		SHAPE_VERTICAL_SECTOR = InstancerExclusionVolume::SHAPE_VERTICAL_SECTOR
	};

	void set_shape(const Shape shape);
	Shape get_shape() const;

	void set_center(const Vector3 center);
	Vector3 get_center() const;

	void set_radius(const float radius);
	float get_radius() const;

	void set_half_extents(const Vector3 half_extents);
	Vector3 get_half_extents() const;

	void set_yaw(const float yaw);
	float get_yaw() const;

	void set_direction_xz(const Vector2 direction);
	Vector2 get_direction_xz() const;

	void set_half_angle(const float half_angle);
	float get_half_angle() const;

	void set_min_y(const float min_y);
	float get_min_y() const;

	void set_max_y(const float max_y);
	float get_max_y() const;

	void set_item_ids(const PackedInt32Array ids);
	PackedInt32Array get_item_ids() const;

	bool is_valid() const;
	AABB get_bounds() const;

	// Copy used by the instancer
	InstancerExclusionVolume to_data() const;

private:
	static void _bind_methods();

	InstancerExclusionVolume _data;
};

} // namespace zylann::voxel

VARIANT_ENUM_CAST(zylann::voxel::VoxelInstancerExclusionVolume::Shape);

#endif // VOXEL_INSTANCER_EXCLUSION_VOLUME_H
