extends SceneTree
# `VoxelInstancer.has_pending_blocks` together with `VoxelLodTerrain.is_area_meshed`, on a small flat terrain.
# Run with: godot --headless --path project --script res://tests/run_instancer_area_ready_tests.gd

const GENERATED_LAYER = 1
const MANUAL_LAYER = 2
const LOD = 1
const SURFACE = AABB(Vector3(-128, 0, -128), Vector3(256, 16, 256))
const NO_SURFACE = AABB(Vector3(0, 64, 0), Vector3(32, 16, 32))
const FAR_AWAY = AABB(Vector3(5000, 0, 0), Vector3(32, 16, 32))
const FAR_ABOVE = AABB(Vector3(0, 5000, 0), Vector3(32, 16, 32))
const MAX_FRAMES = 6000
const SETTLED_FRAMES = 120

var _failures = 0


func _initialize() -> void:
	call_deferred("_run")


func _run() -> void:
	var generator = VoxelGeneratorFlat.new()
	generator.channel = VoxelBuffer.CHANNEL_SDF
	generator.height = 4.0

	var terrain = VoxelLodTerrain.new()
	terrain.generator = generator
	terrain.mesher = VoxelMesherTransvoxel.new()
	terrain.lod_count = 2
	terrain.view_distance = 256

	var instance_generator = VoxelInstanceGenerator.new()
	instance_generator.density = 0.05
	var generated = VoxelInstanceLibraryMultiMeshItem.new()
	generated.lod_index = LOD
	generated.persistent = false
	generated.set_mesh(BoxMesh.new(), 0)
	generated.generator = instance_generator
	var manual = VoxelInstanceLibraryMultiMeshItem.new()
	manual.lod_index = LOD
	manual.persistent = false
	manual.set_mesh(BoxMesh.new(), 0)
	var library = VoxelInstanceLibrary.new()
	library.add_item(GENERATED_LAYER, generated)
	library.add_item(MANUAL_LAYER, manual)
	var instancer = VoxelInstancer.new()
	instancer.library = library
	terrain.add_child(instancer)
	root.add_child(terrain)

	var viewer = VoxelViewer.new()
	viewer.view_distance = 256
	viewer.position = Vector3(0, 8, 0)
	root.add_child(viewer)

	var seen_pending = false
	var complete_counts = []
	var settled = 0
	for frame in MAX_FRAMES:
		await process_frame
		var pending = instancer.has_pending_blocks(GENERATED_LAYER, SURFACE)
		seen_pending = seen_pending or pending
		var complete = terrain.is_area_meshed(SURFACE, LOD) and not pending
		if complete:
			complete_counts.append(instancer.query_instance_transforms(GENERATED_LAYER, SURFACE).size())
			settled += 1
		else:
			settled = 0
		if settled >= SETTLED_FRAMES:
			break

	_check(seen_pending, "the area was pending before it was complete")
	_check(settled >= SETTLED_FRAMES, "the area became complete")
	var count = instancer.query_instance_transforms(GENERATED_LAYER, SURFACE).size()
	_check(count > 0, "the complete area has instances")
	_check(complete_counts.all(func(value): return value == count),
			"the area never reported complete with missing instances")
	_check(not instancer.has_pending_blocks(MANUAL_LAYER, SURFACE), "a layer without a generator completes")

	_check(terrain.is_area_meshed(NO_SURFACE, LOD), "an area without surface is meshed")
	_check(not instancer.has_pending_blocks(GENERATED_LAYER, NO_SURFACE), "an area without surface is complete")
	_check(instancer.query_instance_transforms(GENERATED_LAYER, NO_SURFACE).is_empty(),
			"an area without surface is empty")
	_check(not terrain.is_area_meshed(FAR_AWAY, LOD), "an area beside the loaded terrain is not meshed")
	_check(not terrain.is_area_meshed(FAR_ABOVE, LOD), "an area above the loaded terrain is not meshed")

	viewer.free()
	terrain.free()
	if _failures == 0:
		print("INSTANCER_AREA_READY_TESTS_PASSED")
	quit(1 if _failures > 0 else 0)


func _check(condition: bool, what: String) -> void:
	if not condition:
		_failures += 1
		printerr("FAILED: ", what)
