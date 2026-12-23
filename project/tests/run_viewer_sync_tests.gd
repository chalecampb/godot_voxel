extends SceneTree
# Tasks a `VoxelLodTerrain` schedules must see the current viewers, even before `VoxelEngine` has processed them. When
# they see none, they are cancelled as too far from any viewer, and legacy octree streaming never requests them again.
# Each case makes the frames which follow the scheduling slow, so the workers run the tasks before `VoxelEngine` ticks.
# The first frame case loses mesh tasks. The late viewer case uses a stream, and loses data loading tasks.
# Run with: godot --headless --path project --script res://tests/run_viewer_sync_tests.gd
# Append `-- first_frame` or `-- late_viewer` to run one case. `first_frame` only means something in a new process.

const AREA = AABB(Vector3(-128, 0, -128), Vector3(256, 16, 256))
const LOD = 1
const SLOW_FRAMES = 5
const SLOW_FRAME_MSEC = 300
const IDLE_FRAMES = 300
const TIMEOUT_MSEC = 60000

var _failures := 0


# Must be after the terrain in the tree
class SlowFrames extends Node:
	var remaining := 0

	func _process(_delta: float) -> void:
		if remaining > 0:
			remaining -= 1
			OS.delay_msec(SLOW_FRAME_MSEC)


# Terrain statistics about dropped tasks are reset each time the terrain processes
class Drops:
	var loads := 0
	var meshes := 0

	func add(terrain: VoxelLodTerrain) -> void:
		var stats: Dictionary = terrain.get_statistics()
		loads += stats["dropped_block_loads"]
		meshes += stats["dropped_block_meshs"]


# Must be before the terrain and after `VoxelEngine`'s own node in the tree
class LateViewer extends Node:
	var viewer: VoxelViewer
	var slow_frames: SlowFrames
	var terrain: VoxelLodTerrain
	var drops := Drops.new()

	func _process(_delta: float) -> void:
		# Read here: `VoxelEngine` has reported its drops and the terrain has not reset them yet
		drops.add(terrain)
		if viewer != null and not viewer.is_inside_tree():
			get_tree().root.add_child(viewer)
			slow_frames.remaining = SLOW_FRAMES


func _initialize() -> void:
	call_deferred("_run")


func _run() -> void:
	var cases := OS.get_cmdline_user_args()
	if cases.is_empty() or cases.has("first_frame"):
		await _test_first_frame()
	if cases.is_empty() or cases.has("late_viewer"):
		await _test_viewer_added_to_running_terrain()
	if _failures == 0:
		print("VIEWER_SYNC_TESTS_PASSED")
	quit(1 if _failures > 0 else 0)


# The viewer exists when the terrain first processes, but `VoxelEngine` has never processed yet
func _test_first_frame() -> void:
	var terrain := _create_terrain()
	var viewer := _create_viewer()
	var slow_frames := SlowFrames.new()
	slow_frames.remaining = SLOW_FRAMES
	root.add_child(terrain)
	root.add_child(viewer)
	root.add_child(slow_frames)

	await _check_meshed(terrain, "first_frame", Drops.new(), true)

	slow_frames.free()
	viewer.free()
	terrain.free()


# A viewer appears while a terrain is running without any, after `VoxelEngine` processed in the same frame
func _test_viewer_added_to_running_terrain() -> void:
	# Creates `VoxelEngine`'s node, so the next nodes come after it
	var early_terrain := _create_terrain()
	root.add_child(early_terrain)
	for i in 10:
		await process_frame
	early_terrain.free()

	var late_viewer := LateViewer.new()
	var terrain := _create_terrain()
	terrain.stream = VoxelStreamMemory.new()
	var slow_frames := SlowFrames.new()
	late_viewer.slow_frames = slow_frames
	late_viewer.terrain = terrain
	root.add_child(late_viewer)
	root.add_child(terrain)
	root.add_child(slow_frames)
	for i in 10:
		await process_frame

	var viewer := _create_viewer()
	late_viewer.viewer = viewer

	await _check_meshed(terrain, "late_viewer", late_viewer.drops, false)

	late_viewer.free()
	slow_frames.free()
	viewer.free()
	terrain.free()


func _create_terrain() -> VoxelLodTerrain:
	var generator := VoxelGeneratorFlat.new()
	generator.channel = VoxelBuffer.CHANNEL_SDF
	generator.height = 4.0

	var terrain := VoxelLodTerrain.new()
	terrain.generator = generator
	terrain.mesher = VoxelMesherTransvoxel.new()
	terrain.lod_count = 2
	terrain.view_distance = 256
	return terrain


func _create_viewer() -> VoxelViewer:
	var viewer := VoxelViewer.new()
	viewer.view_distance = 256
	viewer.position = Vector3(0, 8, 0)
	return viewer


# Waits until the area is meshed, or until no voxel task has been pending for a while
# `count_drops` must be false when a node placed before the terrain already counts them
func _check_meshed(terrain: VoxelLodTerrain, what: String, drops: Drops, count_drops: bool) -> void:
	var deadline := Time.get_ticks_msec() + TIMEOUT_MSEC
	var idle := 0
	var meshed := false
	while not meshed and idle < IDLE_FRAMES and Time.get_ticks_msec() < deadline:
		await process_frame
		if count_drops:
			drops.add(terrain)
		var tasks: Dictionary = VoxelEngine.get_stats()["tasks"]
		var pending: int = tasks["streaming"] + tasks["generation"] + tasks["meshing"] + tasks["main_thread"]
		idle = idle + 1 if pending == 0 else 0
		meshed = terrain.is_area_meshed(AREA, LOD)

	print(what, ": meshed=", meshed, " dropped_loads=", drops.loads, " dropped_meshes=", drops.meshes)
	if not meshed:
		_failures += 1
		printerr("FAILED: ", what, ": the area was never meshed")
