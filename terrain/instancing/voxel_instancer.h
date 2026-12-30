#ifndef VOXEL_INSTANCER_H
#define VOXEL_INSTANCER_H

#include "../../constants/voxel_constants.h"
#include "../../streams/instance_data.h"
#include "../../util/containers/fixed_array.h"
#include "../../util/containers/std_unordered_map.h"
#include "../../util/containers/std_unordered_set.h"
#include "../../util/containers/std_vector.h"
#include "../../util/godot/classes/node_3d.h"
#include "../../util/godot/direct_multimesh_instance.h"
#include "../../util/math/box3i.h"
#include "../../util/memory/memory.h"
#include "../../util/thread/mutex.h"
#include "instance_library_item_listener.h"
#include "instancer_exclusion_index.h"
#include "up_mode.h"

#ifdef TOOLS_ENABLED
#include "../../util/godot/core/version.h"
#include "../../util/godot/debug_renderer.h"
#endif

#include <limits>

// I implemented an alternate API to customize instance queries more easily. The approach was to use virtuals and
// temporary buffers instead of templates, because templates would cause a lot of bloat. But when used on the existing
// floating removal function, it made it slightly slower (up to 20% longer). So this keeps the old implementation.
// Note: if we used our own instance cache instead of grabbing it from Godot, the performance difference might be ruled
// out.
#define VOXEL_INSTANCER_USE_SPECIALIZED_FLOATING_INSTANCE_REMOVAL_IMPLEMENTATION

ZN_GODOT_FORWARD_DECLARE(class PhysicsBody3D);

namespace zylann {

class AsyncDependencyTracker;

namespace voxel {

namespace detail {

// Returns mesh 0 for the camera column and its eight horizontal neighbors, mesh 1 otherwise.
unsigned int select_near_mesh_lod_index(
		const Vector3 camera_local_position, const int lod_block_size, const Vector3i block_grid_position
);
unsigned int select_near_mesh_lod_index_with_hide(
		const Vector3 camera_local_position,
		const int lod_block_size,
		const Vector3i block_grid_position,
		const unsigned int current_mesh_lod,
		const float distance_squared,
		const float hide_distance,
		const bool hide_beyond_max_lod
);

} // namespace detail

class VoxelNode;
class VoxelInstancerRigidBody;
class VoxelInstanceComponent;
class VoxelInstanceLibrary;
class VoxelInstanceLibraryItem;
class VoxelInstanceLibrarySceneItem;
class VoxelInstanceLibraryMultiMeshItem;
class VoxelTool;
class VoxelInstancerExclusionVolume;
class SaveBlockDataTask;
class BufferedTaskScheduler;
struct InstanceBlockData;
struct InstancerQuickReloadingCache;
struct InstancerTaskOutputQueue;
struct InstanceLibraryMultiMeshItemSettings;

// Note: a large part of this node could be made generic to support the sole idea of instancing within octants?
// Even nodes like gridmaps could be rebuilt on top of this, if its concept of "grid" was decoupled.
// It is coupled to terrain at the moment because of performance.

// Add-on to voxel nodes, allowing to spawn elements on the surface.
// These elements are rendered with hardware instancing, can have collisions, and also be persistent.
class VoxelInstancer : public Node3D, public IInstanceLibraryItemListener {
	GDCLASS(VoxelInstancer, Node3D)
public:
	static const int MAX_LOD = 8;

	// I didn't want this enum to be here on the C++ side, because it prevents forward-declaring the class it is in.
	// However Godot is forcing me to.
	// `VARIANT_ENUM_CAST(ns1::ns2::Enum)` assumes the enum is in a class, so it generates its name as being `ns2.Enum`,
	// which confuses docs and GDExtension dumps. There doesn't seem to be a way to register that enum as global either.
	using UpMode = zylann::voxel::UpMode;

	VoxelInstancer();
	~VoxelInstancer();

	// Properties

	void set_up_mode(UpMode mode);
	UpMode get_up_mode() const;

	void set_library(Ref<VoxelInstanceLibrary> library);
	Ref<VoxelInstanceLibrary> get_library() const;

	int get_mesh_lod_update_budget_microseconds() const;
	void set_mesh_lod_update_budget_microseconds(const int p_micros);

	int get_collision_update_budget_microseconds() const;
	void set_collision_update_budget_microseconds(const int p_micros);

	void set_fading_enabled(const bool enabled);
	bool get_fading_enabled() const;

	void set_fading_duration(const float fading);
	float get_fading_duration() const;

	// Actions

	void save_all_modified_blocks(
			BufferedTaskScheduler &tasks,
			std::shared_ptr<AsyncDependencyTracker> tracker,
			bool with_flush
	);

	void remove_instances_in_sphere(const Vector3 p_center, const float p_radius);

	// Exclusion volumes. Instances whose origin is inside a volume are not published. Volumes are in the local space
	// of the instancer and are copied when set. These methods must be called from the main thread.

	// Adds a volume, or replaces the one using the same key. Returns `ERR_INVALID_PARAMETER` without changing anything
	// if the volume is null, invalid, or covers too many blocks.
	Error set_exclusion_volume(const int64_t key, Ref<VoxelInstancerExclusionVolume> volume);
	bool remove_exclusion_volume(const int64_t key);
	void clear_exclusion_volumes();
	int get_exclusion_volume_count() const;
	// Increments every time the set of volumes changes
	int64_t get_exclusion_revision() const;
	// Number of blocks queued for refresh, plus blocks being generated again because of a change of volumes
	int get_pending_exclusion_refresh_count() const;

	void set_exclusion_refresh_blocks_per_frame(const int count);
	int get_exclusion_refresh_blocks_per_frame() const;

	Dictionary debug_get_exclusion_stats() const;
	void debug_reset_exclusion_stats();
	// Read-only. Returns world-space Transform3D of every instance of the layer whose origin is inside the area.
	// Works with any renderer, including the dummy (headless) one. Main thread only.
	Array query_instance_transforms(const int layer_id, const AABB area_world) const;
	// True while a block of the layer overlapping the area still awaits its instances. Says nothing about areas whose
	// terrain is not meshed yet (see `VoxelLodTerrain::is_area_meshed`). Main thread only.
	bool has_pending_blocks(const int layer_id, const AABB area_world) const;

	enum NodeConversionFlags {
		NODE_CONVERSION_DUPLICATE_MESHES = 1 << 0,
		NODE_CONVERSION_DUPLICATE_MULTIMESHES = 1 << 1,
		NODE_CONVERSION_INCLUDE_MATERIAL_OVERRIDES = 1 << 2
	};

	Node3D *convert_to_nodes(const uint32_t flags) const;

	// Event handlers

	// void on_data_block_loaded(Vector3i grid_position, unsigned int lod_index, UniquePtr<InstanceBlockData>
	// instances);
	void on_mesh_block_enter(
			const Vector3i render_grid_position,
			const unsigned int lod_index,
			Array surface_arrays,
			const int32_t vertex_range_end,
			const int32_t index_range_end
	);
	void on_mesh_block_exit(const Vector3i render_grid_position, const unsigned int lod_index);
	// Handles a terrain edit at once. Main thread only.
	void on_area_edited(Box3i p_voxel_box);
	// Same, from any other thread: the edit is handled later on the main thread. The caller must make sure the
	// instancer isn't detached meanwhile (terrains hold a mutex).
	void queue_area_edit(const Box3i p_voxel_box);
	void on_body_removed(Vector3i data_block_position, unsigned int render_block_index, unsigned int instance_index);
	void on_scene_instance_removed(
			Vector3i data_block_position,
			unsigned int render_block_index,
			unsigned int instance_index
	);
	void on_scene_instance_modified(Vector3i data_block_position, unsigned int render_block_index);
	void on_data_block_saved(Vector3i data_grid_position, unsigned int lod_index);

	// Internal properties

	void set_mesh_block_size_po2(unsigned int p_mesh_block_size_po2);
	void set_data_block_size_po2(unsigned int p_data_block_size_po2);
	void update_mesh_lod_distances_from_parent();

	int get_library_item_id_from_render_block_index(unsigned render_block_index) const;

	// Debug

	int debug_get_block_count() const;
	void debug_get_instance_counts(StdUnorderedMap<uint32_t, uint32_t> &counts_per_layer) const;
	void debug_dump_as_scene(String fpath) const;
	Node *debug_dump_as_nodes() const;

	void debug_set_draw_enabled(bool enabled);
	bool debug_is_draw_enabled() const;

	enum DebugDrawFlag { //
		DEBUG_DRAW_ALL_BLOCKS,
		DEBUG_DRAW_EDITED_BLOCKS,
		DEBUG_DRAW_FLAGS_COUNT
	};

	void debug_set_draw_flag(DebugDrawFlag flag_index, bool enabled);
	bool debug_get_draw_flag(DebugDrawFlag flag_index) const;

	Dictionary debug_get_block_infos(const Vector3 world_position, const int item_id);

	// Editor

#ifdef TOOLS_ENABLED
#if defined(ZN_GODOT)
	PackedStringArray get_configuration_warnings() const override;
#elif defined(ZN_GODOT_EXTENSION)
	PackedStringArray _get_configuration_warnings() const override;
#endif
	virtual void get_configuration_warnings(PackedStringArray &warnings) const;
#endif

protected:
	void _notification(int p_what);

private:
	struct Layer;

	void process();
	void process_task_results();
	void process_queued_area_edits();
	void apply_area_edit(const Box3i p_voxel_box);
	void process_exclusion_refresh();
	void process_mesh_lods();
	void process_collision_distances();
	void process_fading();

	void add_layer(int layer_id, int lod_index);
	void remove_layer(int layer_id);
	unsigned int create_block(
			Layer &layer,
			const uint16_t layer_id,
			const Vector3i grid_position,
			const bool pending_instances
	);
	void remove_block(const unsigned int block_index, const bool with_fade_out);
	void set_world(World3D *world);
	void clear_blocks();
	void clear_blocks_in_layer(int layer_id);
	void clear_layers();
	void update_visibility();
	SaveBlockDataTask *save_block(
			Vector3i data_grid_pos,
			int lod_index,
			std::shared_ptr<AsyncDependencyTracker> tracker,
			bool with_flush,
			bool cache_while_saving
	);

	// Get a layer assuming it exists
	Layer &get_layer(int id);
	const Layer &get_layer_const(int id) const;

	void regenerate_layer(uint16_t layer_id, bool regenerate_blocks);
	void update_layer_meshes(int layer_id);
	void update_layer_scenes(int layer_id);
	void create_render_blocks(
			const Vector3i grid_position,
			const int lod_index,
			Array surface_arrays,
			const int32_t vertex_range_end,
			const int32_t index_range_end
	);

	struct Block;

	// Removes from `transforms` (relative to the block) those inside exclusion volumes. Must be used on every list of
	// transforms before it is published. Returns true if any were removed.
	bool apply_exclusion_filter(
			const uint16_t layer_id,
			const Vector3i grid_position,
			const unsigned int lod_index,
			StdVector<Transform3f> &transforms
	);
	void enqueue_exclusion_refresh(
			const InstancerExclusionVolume *old_volume,
			const InstancerExclusionVolume *new_volume
	);
	void refilter_block(const unsigned int block_index);
	// Returns false if the block can't be generated again, in which case it should be filtered instead
	bool regenerate_block_async(const unsigned int block_index);
	bool publish_block_transforms(const unsigned int block_index, Span<const Transform3f> transforms);
	void update_exclusion_cell_size();
	// Forgets the pre-filter transforms of blocks touched by a terrain edit
	void drop_unfiltered_transforms_in_area(const Box3i p_voxel_box);

	class IAreaOperation {
	public:
		struct Result {
			bool modified;
		};
		virtual ~IAreaOperation() {}
		virtual Result execute(Block &block) = 0;
	};

	void do_area_operation(const AABB p_aabb, IAreaOperation &op);
	void do_area_operation(const Box3i p_voxel_box, IAreaOperation &op);

#ifdef TOOLS_ENABLED
	void process_gizmos();
#endif

	struct SceneInstance {
		// Owned by the scene tree.
		VoxelInstanceComponent *component = nullptr;
		Node3D *root = nullptr;
	};

	SceneInstance create_scene_instance(
			const VoxelInstanceLibrarySceneItem &scene_item,
			int instance_index,
			unsigned int block_index,
			Transform3D transform,
			int data_block_size_po2
	);

	void update_block_from_transforms(
			int block_index,
			Span<const Transform3f> transforms,
			const Vector3i grid_position,
			Layer &layer,
			const VoxelInstanceLibraryItem &item_base,
			const uint16_t layer_id,
			World3D &world,
			const Transform3D &block_transform,
			const Vector3 block_local_position
	);

	void update_multimesh_block_from_transforms(
			Block &block,
			const unsigned int block_index,
			const Transform3D &block_global_transform,
			const Vector3 block_local_position,
			Span<const Transform3f> transforms,
			const VoxelInstanceLibraryMultiMeshItem &item,
			World3D &world
	);

	void update_scene_block_from_transforms(
			Block &block,
			const unsigned int block_index,
			const Vector3 block_local_position,
			Span<const Transform3f> transforms,
			const VoxelInstanceLibrarySceneItem &scene_item
	);

	void update_multimesh_block_colliders(
			Block &block,
			const uint32_t block_index,
			const InstanceLibraryMultiMeshItemSettings &settings,
			Span<const Transform3f> transforms,
			const Vector3 block_local_position
	);

	void destroy_multimesh_block_colliders(Block &block);

	void on_library_item_changed(int item_id, IInstanceLibraryItemListener::ChangeType change) override;

	struct MMRemovalAction {
		struct Context {
			VoxelInstancer *instancer = nullptr;
			VoxelInstanceLibraryMultiMeshItem *item = nullptr;
		};
		Context context;

		typedef void (*Callback)(Context, const Transform3D &);
		Callback callback = nullptr;

		inline bool is_valid() const {
			return callback != nullptr;
		}

		inline void call(const Transform3D &t) const {
#ifdef DEV_ENABLED
			ZN_ASSERT(callback != nullptr);
#endif
			(*callback)(context, t);
		}
	};

	static MMRemovalAction get_mm_removal_action(VoxelInstancer *instancer, VoxelInstanceLibraryMultiMeshItem *mm_item);

	void remove_floating_instances(const Box3i voxel_box);

#ifdef VOXEL_INSTANCER_USE_SPECIALIZED_FLOATING_INSTANCE_REMOVAL_IMPLEMENTATION
	static void remove_floating_multimesh_instances(
			Block &block,
			const Transform3D &parent_transform,
			const Box3i p_voxel_box,
			const VoxelTool &voxel_tool,
			const int block_size_po2,
			const float sd_threshold,
			const float sd_offset,
			const bool bidirectional,
			const MMRemovalAction removal_action
	);

	static void remove_floating_scene_instances(
			Block &block,
			const Transform3D &parent_transform,
			const Box3i p_voxel_box,
			const VoxelTool &voxel_tool,
			const int block_size_po2,
			const float sd_threshold,
			const float sd_offset,
			const bool bidirectional
	);
#endif

	static void get_instance_positions_local(
			const Block &block,
			const unsigned int base_block_size,
			StdVector<Vector3f> &dst_positions,
			StdVector<Vector3f> *dst_normals
	);

	static void get_instance_transforms_local(const Block &block, StdVector<Transform3f> &dst);

	static void remove_instances_by_index(
			Block &block,
			const uint32_t base_block_size,
			Span<const uint32_t> ascending_indices,
			const MMRemovalAction mm_removal_action
	);

	static void remove_scene_instances_by_index(Block &block, Span<const uint32_t> ascending_indices);

	static void remove_multimesh_instances_by_index(
			Block &block,
			const uint32_t base_block_size,
			Span<const uint32_t> ascending_indices,
			const MMRemovalAction action
	);

	static void update_mesh_from_mesh_lod(
			Block &block,
			const InstanceLibraryMultiMeshItemSettings &settings,
			bool hide_beyond_max_lod,
			bool instancer_is_visible
	);

	Dictionary _b_debug_get_instance_counts() const;

	static void _bind_methods();

	// TODO Rename RenderBlock?
	struct Block {
		uint16_t layer_id = 0;
		// Distance-based LOD index.
		// Can be one index higher than max mesh lod count in case it should hide beyond last LOD
		uint8_t current_mesh_lod = 0;
		// LOD index corresponding to the terrain's ground chunk system
		uint8_t lod_index = 0;
		// If true, the block is waiting to be populated asynchronously. We create blocks in this state so when async
		// generation completes, we can check if the block is still present.
		// TODO Unused?
		bool pending_instances = false;
		// Identifies the latest request to produce instances for this block. Results of older requests are discarded.
		uint32_t generation_request_id = 0;
		// True while the result of the latest request has not been processed yet
		bool awaiting_result = false;
		// True when the latest request was triggered by a change of exclusion volumes
		bool regenerate_in_flight = false;
		// Used for distance-filtered colliders feature
		bool distance_colliders_active = false;
		// Position in mesh block coordinate system
		Vector3i grid_position;
		zylann::godot::DirectMultiMeshInstance multimesh_instance;
		// For physics we use nodes because it's easier to manage.
		// Such instances may be less numerous.
		// If the item associated to this block has no collisions, this will be empty.
		// Indices in the vector correspond to index of the instance in multimesh.
		StdVector<VoxelInstancerRigidBody *> bodies;
		StdVector<SceneInstance> scene_instances;
		// MultiMesh items only: the transforms as they were before exclusion volumes removed some of them, so removing a
		// volume restores them exactly. Only valid when `has_unfiltered` is true.
		StdVector<Transform3f> unfiltered_transforms;
		bool has_unfiltered = false;
		// True when exclusion volumes removed instances from what the block shows. If they were not kept, bringing them
		// back requires generating the block again.
		bool lacks_excluded_instances = false;
		// MultiMesh items only: CPU copy of the transforms currently shown, so filtering does not read the GPU buffer
		// back. Only valid when `has_shown` is true.
		StdVector<Transform3f> shown_transforms;
		bool has_shown = false;

		// Must be used when the terrain or the instances change for a reason other than exclusion volumes
		inline void drop_unfiltered_transforms() {
			unfiltered_transforms = StdVector<Transform3f>();
			has_unfiltered = false;
		}

		// Must be used when instances of the MultiMesh are modified in place
		inline void drop_shown_transforms() {
			shown_transforms = StdVector<Transform3f>();
			has_shown = false;
		}
	};

	struct Layer {
		unsigned int lod_index;
		// Blocks indexed by grid position.
		// Keys follow the mesh block coordinate system.
		StdUnorderedMap<Vector3i, unsigned int> blocks;
	};

	struct MeshLodDistances {
		// Multimesh LOD updates based on the distance between the camera and the center of the block.
		// Two distances are used to implement hysteresis, which allows to avoid oscillating too fast between lods.

		// TODO Need to investigate if Godot 4 implements LOD for multimeshes
		// Despite this, due to how Godot 4 implements LOD, it may still be beneficial to have a custom LOD system,
		// so we can switch to impostors rather than only decimating geometry

		// Distance above which the mesh starts being used, taking precedence over meshes of lower distance.
		float enter_distance_squared;
		// Distance under which the mesh stops being used
		float exit_distance_squared;
	};

	struct Lod : public NonCopyable {
		// Unordered list of layer IDs using this LOD level.
		StdVector<int> layers;

		// Blocks that have unsaved changes.
		// Keys follows the data block coordinate system.
		// Can contain coordinates where no instance blocks are present (can happen because of support for render blocks
		// being twice as big; not ideal, but shouldn't cause issues)
		StdUnorderedSet<Vector3i> modified_blocks;

		// This is a temporary place to store loaded instances data while it's not visible yet.
		// These instances are user-authored ones. If a block does not have an entry there,
		// it will get generated instances.
		// Keys follows the data block coordinate system.
		// Can't use Godot's `HashMap` because it lacks move semantics.
		// StdUnorderedMap<Vector3i, UniquePtr<InstanceBlockData>> loaded_instances_data;

		// Blocks that contain edited data (not generated).
		// Keys follows the data block coordinate system.
		StdUnorderedSet<Vector3i> edited_data_blocks;

		std::shared_ptr<InstancerQuickReloadingCache> quick_reload_cache;

		// FixedArray<MeshLodDistances, VoxelInstanceLibraryMultiMeshItem::MAX_MESH_LODS> mesh_lod_distances;
	};

	UpMode _up_mode = UP_MODE_POSITIVE_Y;

	FixedArray<Lod, MAX_LOD> _lods;

	// Does not have nulls. Indices matter.
	StdVector<UniquePtr<Block>> _blocks;

	// Each layer corresponds to a library item. Addresses of values in the map are expected to be stable.
	StdUnorderedMap<int, Layer> _layers;

	Ref<VoxelInstanceLibrary> _library;

	VoxelNode *_parent = nullptr;
	unsigned int _parent_data_block_size_po2 = constants::DEFAULT_BLOCK_SIZE_PO2;
	unsigned int _parent_mesh_block_size_po2 = constants::DEFAULT_BLOCK_SIZE_PO2;
	FixedArray<float, MAX_LOD> _mesh_lod_distances;
	// Vector3 _mesh_lod_last_update_camera_position;
	// float _mesh_lod_update_camera_threshold_distance = 8.f;
	unsigned int _mesh_lod_time_sliced_block_index = 0;
	uint32_t _mesh_lod_update_budget_microseconds = 500;
	Vector2i _near_mesh_last_camera_column;
	bool _near_mesh_camera_column_valid = false;

	unsigned int _collision_distance_time_sliced_block_index = 0;
	uint32_t _collision_distance_update_budget_microseconds = 500;

	std::shared_ptr<InstancerTaskOutputQueue> _loading_results;

	// Edits made on other threads, not handled yet, in order
	static const unsigned int MAX_QUEUED_AREA_EDITS = 64;
	BinaryMutex _queued_area_edits_mutex;
	StdVector<Box3i> _queued_area_edits;

	InstancerExclusionIndex _exclusion_index;
	InstancerExclusionRefreshQueue _exclusion_refresh_queue;
	uint32_t _next_request_id = 0;
	int64_t _exclusion_revision = 0;
	unsigned int _exclusion_refresh_blocks_per_frame = 16;

	struct ExclusionStats {
		uint64_t refiltered_blocks = 0;
		uint64_t regenerated_blocks = 0;
		uint64_t filtered_instances = 0;
		uint64_t volume_tests = 0;
		// Times filtering had to read the instances of a MultiMesh back from the rendering server
		uint64_t buffer_readbacks = 0;
	};
	ExclusionStats _exclusion_stats;

	struct FadingInBlock {
		uint16_t layer_id = 0;
		Vector3i grid_position;
		float progress = 0.f;
	};

	struct FadingOutBlock {
		float progress = 0.f;
		zylann::godot::DirectMultiMeshInstance multimesh_instance;
	};

	StdVector<FadingInBlock> _fading_in_blocks;
	StdVector<FadingOutBlock> _fading_out_blocks;
	float _fading_duration = 0.3f;
	bool _fading_enabled = false;

#ifdef TOOLS_ENABLED
	zylann::godot::DebugRenderer _debug_renderer;
	bool _gizmos_enabled = false;
	uint8_t _debug_draw_flags = 0;
#endif
};

} // namespace voxel
} // namespace zylann

VARIANT_ENUM_CAST(zylann::voxel::VoxelInstancer::UpMode);
VARIANT_ENUM_CAST(zylann::voxel::VoxelInstancer::DebugDrawFlag);

#endif // VOXEL_INSTANCER_H
