#include "voxel_instancer_exclusion_volume.h"

#ifdef ZN_GODOT
#include "../../util/godot/core/class_db.h"
#endif

namespace zylann::voxel {

void VoxelInstancerExclusionVolume::set_shape(const Shape shape) {
	_data.shape = static_cast<InstancerExclusionVolume::Shape>(shape);
}

VoxelInstancerExclusionVolume::Shape VoxelInstancerExclusionVolume::get_shape() const {
	return static_cast<Shape>(_data.shape);
}

void VoxelInstancerExclusionVolume::set_center(const Vector3 center) {
	_data.center = Vector3f(center.x, center.y, center.z);
}

Vector3 VoxelInstancerExclusionVolume::get_center() const {
	return Vector3(_data.center.x, _data.center.y, _data.center.z);
}

void VoxelInstancerExclusionVolume::set_radius(const float radius) {
	_data.radius = radius;
}

float VoxelInstancerExclusionVolume::get_radius() const {
	return _data.radius;
}

void VoxelInstancerExclusionVolume::set_half_extents(const Vector3 half_extents) {
	_data.half_extents = Vector3f(half_extents.x, half_extents.y, half_extents.z);
}

Vector3 VoxelInstancerExclusionVolume::get_half_extents() const {
	return Vector3(_data.half_extents.x, _data.half_extents.y, _data.half_extents.z);
}

void VoxelInstancerExclusionVolume::set_yaw(const float yaw) {
	_data.yaw = yaw;
}

float VoxelInstancerExclusionVolume::get_yaw() const {
	return _data.yaw;
}

void VoxelInstancerExclusionVolume::set_direction_xz(const Vector2 direction) {
	_data.direction_x = direction.x;
	_data.direction_z = direction.y;
}

Vector2 VoxelInstancerExclusionVolume::get_direction_xz() const {
	return Vector2(_data.direction_x, _data.direction_z);
}

void VoxelInstancerExclusionVolume::set_half_angle(const float half_angle) {
	_data.half_angle = half_angle;
}

float VoxelInstancerExclusionVolume::get_half_angle() const {
	return _data.half_angle;
}

void VoxelInstancerExclusionVolume::set_min_y(const float min_y) {
	_data.min_y = min_y;
}

float VoxelInstancerExclusionVolume::get_min_y() const {
	return _data.min_y;
}

void VoxelInstancerExclusionVolume::set_max_y(const float max_y) {
	_data.max_y = max_y;
}

float VoxelInstancerExclusionVolume::get_max_y() const {
	return _data.max_y;
}

void VoxelInstancerExclusionVolume::set_item_ids(const PackedInt32Array ids) {
	_data.item_ids.resize(ids.size());
	for (int i = 0; i < ids.size(); ++i) {
		_data.item_ids[i] = ids[i];
	}
}

PackedInt32Array VoxelInstancerExclusionVolume::get_item_ids() const {
	PackedInt32Array ids;
	ids.resize(_data.item_ids.size());
	for (size_t i = 0; i < _data.item_ids.size(); ++i) {
		ids.set(i, _data.item_ids[i]);
	}
	return ids;
}

bool VoxelInstancerExclusionVolume::is_valid() const {
	return _data.is_valid();
}

AABB VoxelInstancerExclusionVolume::get_bounds() const {
	if (!_data.is_valid()) {
		return AABB();
	}
	const Box3f b = _data.get_bounds();
	return AABB(Vector3(b.min.x, b.min.y, b.min.z), Vector3(b.max.x - b.min.x, b.max.y - b.min.y, b.max.z - b.min.z));
}

InstancerExclusionVolume VoxelInstancerExclusionVolume::to_data() const {
	return _data;
}

void VoxelInstancerExclusionVolume::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_shape", "shape"), &VoxelInstancerExclusionVolume::set_shape);
	ClassDB::bind_method(D_METHOD("get_shape"), &VoxelInstancerExclusionVolume::get_shape);

	ClassDB::bind_method(D_METHOD("set_center", "center"), &VoxelInstancerExclusionVolume::set_center);
	ClassDB::bind_method(D_METHOD("get_center"), &VoxelInstancerExclusionVolume::get_center);

	ClassDB::bind_method(D_METHOD("set_radius", "radius"), &VoxelInstancerExclusionVolume::set_radius);
	ClassDB::bind_method(D_METHOD("get_radius"), &VoxelInstancerExclusionVolume::get_radius);

	ClassDB::bind_method(
			D_METHOD("set_half_extents", "half_extents"), &VoxelInstancerExclusionVolume::set_half_extents
	);
	ClassDB::bind_method(D_METHOD("get_half_extents"), &VoxelInstancerExclusionVolume::get_half_extents);

	ClassDB::bind_method(D_METHOD("set_yaw", "yaw"), &VoxelInstancerExclusionVolume::set_yaw);
	ClassDB::bind_method(D_METHOD("get_yaw"), &VoxelInstancerExclusionVolume::get_yaw);

	ClassDB::bind_method(D_METHOD("set_direction_xz", "direction"), &VoxelInstancerExclusionVolume::set_direction_xz);
	ClassDB::bind_method(D_METHOD("get_direction_xz"), &VoxelInstancerExclusionVolume::get_direction_xz);

	ClassDB::bind_method(D_METHOD("set_half_angle", "half_angle"), &VoxelInstancerExclusionVolume::set_half_angle);
	ClassDB::bind_method(D_METHOD("get_half_angle"), &VoxelInstancerExclusionVolume::get_half_angle);

	ClassDB::bind_method(D_METHOD("set_min_y", "min_y"), &VoxelInstancerExclusionVolume::set_min_y);
	ClassDB::bind_method(D_METHOD("get_min_y"), &VoxelInstancerExclusionVolume::get_min_y);

	ClassDB::bind_method(D_METHOD("set_max_y", "max_y"), &VoxelInstancerExclusionVolume::set_max_y);
	ClassDB::bind_method(D_METHOD("get_max_y"), &VoxelInstancerExclusionVolume::get_max_y);

	ClassDB::bind_method(D_METHOD("set_item_ids", "ids"), &VoxelInstancerExclusionVolume::set_item_ids);
	ClassDB::bind_method(D_METHOD("get_item_ids"), &VoxelInstancerExclusionVolume::get_item_ids);

	ClassDB::bind_method(D_METHOD("is_valid"), &VoxelInstancerExclusionVolume::is_valid);
	ClassDB::bind_method(D_METHOD("get_bounds"), &VoxelInstancerExclusionVolume::get_bounds);

	ADD_PROPERTY(
			PropertyInfo(Variant::INT, "shape", PROPERTY_HINT_ENUM, "Sphere,Box,VerticalSector"),
			"set_shape",
			"get_shape"
	);
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "center"), "set_center", "get_center");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "radius"), "set_radius", "get_radius");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "half_extents"), "set_half_extents", "get_half_extents");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "yaw"), "set_yaw", "get_yaw");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR2, "direction_xz"), "set_direction_xz", "get_direction_xz");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "half_angle"), "set_half_angle", "get_half_angle");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "min_y"), "set_min_y", "get_min_y");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_y"), "set_max_y", "get_max_y");
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_INT32_ARRAY, "item_ids"), "set_item_ids", "get_item_ids");

	BIND_ENUM_CONSTANT(SHAPE_SPHERE);
	BIND_ENUM_CONSTANT(SHAPE_BOX);
	BIND_ENUM_CONSTANT(SHAPE_VERTICAL_SECTOR);
}

} // namespace zylann::voxel
