extends SceneTree
# A voxel edit made from a worker thread leaves a `VoxelInstancer` with the same instances as the same edit made
# on the main thread, once the instancer has processed.
# Run with: godot --headless --path project --script res://tests/run_instancer_worker_edit_tests.gd

const LAYER = 1
const SURFACE = AABB(Vector3(-64, 0, -64), Vector3(128, 16, 128))
const HOLE_CENTER = Vector3(0, 4, 0)
const HOLE_RADIUS = 6.0
const MAX_FRAMES = 6000

var _failures = 0


func _initialize() -> void:
	call_deferred("_run")


func _run() -> void:
	var main_result = await _edit_and_query(false)
	var worker_result = await _edit_and_query(true)

	_check(main_result.size() > 0, "instances remain after the edit")
	_check(worker_result == main_result, "a worker edit gives the same instances as a main thread edit")

	if _failures == 0:
		print("INSTANCER_WORKER_EDIT_TESTS_PASSED")
	quit(1 if _failures > 0 else 0)


# Digs a hole in a new terrain and returns the instances left around it
func _edit_and_query(on_worker: bool) -> Array:
	var generator = VoxelGeneratorFlat.new()
	generator.channel = VoxelBuffer.CHANNEL_SDF
	generator.height = 4.0

	var terrain = VoxelLodTerrain.new()
	terrain.generator = generator
	terrain.mesher = VoxelMesherTransvoxel.new()
	terrain.lod_count = 1
	terrain.view_distance = 128

	var instance_generator = VoxelInstanceGenerator.new()
	instance_generator.density = 0.2
	var item = VoxelInstanceLibraryMultiMeshItem.new()
	item.lod_index = 0
	item.persistent = false
	item.set_mesh(BoxMesh.new(), 0)
	item.generator = instance_generator
	var library = VoxelInstanceLibrary.new()
	library.add_item(LAYER, item)
	var instancer = VoxelInstancer.new()
	instancer.library = library
	terrain.add_child(instancer)
	root.add_child(terrain)

	var viewer = VoxelViewer.new()
	viewer.view_distance = 128
	viewer.position = Vector3(0, 8, 0)
	root.add_child(viewer)

	var ready = false
	for frame in MAX_FRAMES:
		await process_frame
		if terrain.is_area_meshed(SURFACE, 0) and not instancer.has_pending_blocks(LAYER, SURFACE):
			ready = true
			break
	_check(ready, "the area became complete")

	var count_before = instancer.query_instance_transforms(LAYER, SURFACE).size()
	var tool = terrain.get_voxel_tool()
	tool.mode = VoxelTool.MODE_REMOVE

	if on_worker:
		var task = WorkerThreadPool.add_task(func(): tool.do_sphere(HOLE_CENTER, HOLE_RADIUS))
		# No frame passes while waiting, so the instancer has not processed yet
		WorkerThreadPool.wait_for_task_completion(task)
		_check(instancer.query_instance_transforms(LAYER, SURFACE).size() == count_before,
				"a worker edit leaves the instances to the main thread")
		for frame in MAX_FRAMES:
			await process_frame
			if instancer.query_instance_transforms(LAYER, SURFACE).size() < count_before:
				break
	else:
		tool.do_sphere(HOLE_CENTER, HOLE_RADIUS)

	var transforms = instancer.query_instance_transforms(LAYER, SURFACE)
	_check(transforms.size() < count_before, "the edit removed instances")
	transforms.sort_custom(func(a, b): return var_to_str(a) < var_to_str(b))

	viewer.free()
	terrain.free()
	return transforms


func _check(condition: bool, what: String) -> void:
	if not condition:
		_failures += 1
		printerr("FAILED: ", what)
