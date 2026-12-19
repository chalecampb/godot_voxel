#include "test_gpu_edit_generation.h"
#include "../../constants/voxel_constants.h"
#include "../../edition/voxel_mesh_sdf_gd.h"
#include "../../engine/gpu/gpu_task_runner.h"
#include "../../engine/voxel_engine.h"
#include "../../generators/gpu_edit_block_generation.h"
#include "../../generators/graph/voxel_generator_graph.h"
#include "../../generators/voxel_generator.h"
#include "../../modifiers/voxel_modifier_mesh.h"
#include "../../modifiers/voxel_modifier_stack.h"
#include "../../storage/voxel_buffer.h"
#include "../../storage/voxel_data.h"
#include "../../util/containers/std_vector.h"
#include "../../util/godot/classes/array_mesh.h"
#include "../../util/godot/classes/mesh.h"
#include "../../util/godot/classes/rendering_server.h"
#include "../../util/testing/test_macros.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <thread>

namespace zylann::voxel::tests {

namespace {

// Does not support shaders, so edit generation can only take the CPU path.
class CountingCpuGenerator : public VoxelGenerator {
	GDCLASS(CountingCpuGenerator, VoxelGenerator)
public:
	std::atomic<int> full_calls{ 0 };

	Result generate_block(VoxelQueryData input) override {
		++full_calls;
		input.voxel_buffer.fill_f(constants::SDF_FAR_INSIDE, VoxelBuffer::CHANNEL_SDF);
		return Result();
	}
};

const Box3i EDIT_BOX(Vector3i(-20, -20, -20), Vector3i(40, 40, 40));

unsigned int count_blocks_in(const Box3i voxel_box, const unsigned int block_size, const unsigned int lod_count) {
	unsigned int count = 0;
	for (unsigned int lod_index = 0; lod_index < lod_count; ++lod_index) {
		count += Vector3iUtil::get_volume_u64(voxel_box.downscaled(block_size << lod_index).size);
	}
	return count;
}

} // namespace

// Requirements: WRLD-08
void test_gpu_edit_generation_falls_back_to_cpu_without_gpu_path() {
	Ref<CountingCpuGenerator> generator;
	generator.instantiate();

	VoxelData data;
	data.set_bounds(Box3i(Vector3iUtil::create(-5000), Vector3iUtil::create(10000)));
	data.set_streaming_enabled(false);
	data.set_generator(generator);
	data.set_gpu_edit_generation(true);
	ZN_TEST_ASSERT(data.is_gpu_edit_generation_enabled());

	data.pre_generate_box(EDIT_BOX);

	const unsigned int expected = count_blocks_in(EDIT_BOX, data.get_block_size(), data.get_lod_count());
	ZN_TEST_ASSERT(expected > 0);
	ZN_TEST_ASSERT(data.get_gpu_generated_edit_block_count() == 0);
	ZN_TEST_ASSERT(data.get_cpu_generated_edit_block_count() == expected);
	ZN_TEST_ASSERT(unsigned(generator->full_calls.load()) == expected);
	std::shared_ptr<VoxelBuffer> first_block[1];
	data.get_blocks_with_voxel_data(Box3i(Vector3i(-2, -2, -2), Vector3i(1, 1, 1)), 0, Span<std::shared_ptr<VoxelBuffer>>(first_block, 1));
	ZN_TEST_ASSERT(first_block[0] != nullptr);

	// A second call finds everything already generated.
	data.pre_generate_box(EDIT_BOX);
	ZN_TEST_ASSERT(data.get_cpu_generated_edit_block_count() == expected);
}

// Requirements: WRLD-08
void test_gpu_edit_wait_registry_cancel_wakes_and_flags() {
	GPUEditWaitRegistry registry;
	std::shared_ptr<GPUEditWait> waiting = std::make_shared<GPUEditWait>();
	std::shared_ptr<GPUEditWait> removed = std::make_shared<GPUEditWait>();
	registry.add(waiting);
	registry.add(removed);
	registry.remove(removed);

	registry.cancel_all();

	ZN_TEST_ASSERT(waiting->cancelled->load());
	ZN_TEST_ASSERT(!removed->cancelled->load());
	// Posted by the cancel: a waiter blocked in wait() returns instead of sleeping on the GPU queue.
	waiting->wake.wait();

	// A terrain with nothing waiting can be cancelled.
	VoxelData data;
	data.cancel_gpu_edit_generation();
}

#ifdef VOXEL_ENABLE_GPU

namespace {

bool has_rendering_device() {
	RenderingServer *rs = RenderingServer::get_singleton();
	return rs != nullptr && rs->get_rendering_device() != nullptr;
}

// Waits for `condition`, giving up after a generous bound so a deadlock fails the test instead of hanging it.
template <typename F>
bool wait_for(F condition) {
	for (unsigned int i = 0; i < 20000; ++i) {
		if (condition()) {
			return true;
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}
	return condition();
}

Ref<VoxelGeneratorGraph> make_wavy_plane_generator() {
	Ref<VoxelGeneratorGraph> generator;
	generator.instantiate();
	pg::VoxelGraphFunction &g = **generator->get_main_function();
	// Wavy plane: sin(x) + sin(z) + y - 1.5
	const uint32_t n_x = g.create_node(pg::VoxelGraphFunction::NODE_INPUT_X, Vector2());
	const uint32_t n_y = g.create_node(pg::VoxelGraphFunction::NODE_INPUT_Y, Vector2());
	const uint32_t n_z = g.create_node(pg::VoxelGraphFunction::NODE_INPUT_Z, Vector2());
	const uint32_t n_add1 = g.create_node(pg::VoxelGraphFunction::NODE_ADD, Vector2());
	const uint32_t n_add2 = g.create_node(pg::VoxelGraphFunction::NODE_ADD, Vector2());
	const uint32_t n_add3 = g.create_node(pg::VoxelGraphFunction::NODE_ADD, Vector2());
	const uint32_t n_sin1 = g.create_node(pg::VoxelGraphFunction::NODE_SIN, Vector2());
	const uint32_t n_sin2 = g.create_node(pg::VoxelGraphFunction::NODE_SIN, Vector2());
	const uint32_t n_out_sd = g.create_node(pg::VoxelGraphFunction::NODE_OUTPUT_SDF, Vector2());
	g.add_connection(n_x, 0, n_sin1, 0);
	g.add_connection(n_z, 0, n_sin2, 0);
	g.add_connection(n_sin1, 0, n_add1, 0);
	g.add_connection(n_sin2, 0, n_add1, 1);
	g.add_connection(n_add1, 0, n_add2, 0);
	g.add_connection(n_y, 0, n_add2, 1);
	g.add_connection(n_add2, 0, n_add3, 0);
	g.set_node_default_input(n_add3, 1, -1.5f);
	g.add_connection(n_add3, 0, n_out_sd, 0);
	const pg::CompilationResult result = generator->compile(false);
	ZN_TEST_ASSERT_V(result.success, generator);
	return generator;
}

bool compile_block_shader(VoxelGenerator &generator) {
	generator.compile_shaders();
	return wait_for([&generator]() {
		std::shared_ptr<ComputeShader> shader = generator.get_block_rendering_shader();
		return shader != nullptr && shader->is_compilation_complete();
	}) && generator.get_block_rendering_shader()->is_compilation_successful();
}

// Height of the SDF zero crossing in one column of vertically stacked blocks (bottom block first), in LOD0 units
// relative to the first block. NAN when the column has no crossing.
float column_surface_height(
		const StdVector<std::shared_ptr<VoxelBuffer>> &column,
		const unsigned int x,
		const unsigned int z,
		const unsigned int lod_index
) {
	const int block_height = column[0]->get_size().y;
	const int total = block_height * int(column.size());
	for (int y = total - 1; y > 0; --y) {
		const float above = column[y / block_height]->get_voxel_f(x, y % block_height, z, VoxelBuffer::CHANNEL_SDF);
		const float below =
				column[(y - 1) / block_height]->get_voxel_f(x, (y - 1) % block_height, z, VoxelBuffer::CHANNEL_SDF);
		if (above >= 0.f && below < 0.f) {
			return (float(y - 1) + (-below) / (above - below)) * float(1 << lod_index);
		}
	}
	return NAN;
}

// A task for the GPU runner that blocks it inside `prepare` until released.
class BlockingGPUTask : public IGPUTask {
public:
	std::atomic<bool> prepare_entered{ false };
	std::atomic<bool> release{ false };

	void prepare(GPUTaskContext &ctx) override {
		prepare_entered = true;
		while (!release.load()) {
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}
	}

	void collect(GPUTaskContext &ctx) override {}
};

class CancelledGPUTask : public IGPUTask {
public:
	CancelledGPUTask(std::atomic<unsigned int> &p_prepared, std::atomic<unsigned int> &p_destroyed) :
			prepared(p_prepared), destroyed(p_destroyed) {}

	~CancelledGPUTask() {
		++destroyed;
	}

	bool is_cancelled() const override {
		return true;
	}

	void prepare(GPUTaskContext &ctx) override {
		++prepared;
	}

	void collect(GPUTaskContext &ctx) override {}

	std::atomic<unsigned int> &prepared;
	std::atomic<unsigned int> &destroyed;
};

} // namespace

// Requirements: WRLD-08
void test_gpu_edit_generation_matches_cpu_at_lod_0_1_2() {
	if (!has_rendering_device()) {
		ZN_PRINT_WARNING("No RenderingDevice, GPU edit generation parity was not tested.");
		return;
	}
	VoxelEngine::get_singleton().try_initialize_gpu_features();
	Ref<VoxelGeneratorGraph> generator = make_wavy_plane_generator();
	ZN_TEST_ASSERT(compile_block_shader(**generator));
	ZN_TEST_ASSERT(wait_for([]() { return VoxelEngine::get_singleton().is_gpu_runner_usable(); }));

	const unsigned int lod_count = 3;
	VoxelData cpu_data;
	VoxelData gpu_data;
	VoxelData *datas[2] = { &cpu_data, &gpu_data };
	for (VoxelData *data : datas) {
		data->set_bounds(Box3i(Vector3iUtil::create(-5000), Vector3iUtil::create(10000)));
		data->set_lod_count(lod_count);
		data->set_streaming_enabled(false);
		data->set_generator(generator);
	}
	gpu_data.set_gpu_edit_generation(true);

	const Box3i box(Vector3i(-48, -32, -48), Vector3i(96, 64, 96));
	cpu_data.pre_generate_box(box);
	gpu_data.pre_generate_box(box);

	ZN_TEST_ASSERT(gpu_data.get_gpu_generated_edit_block_count() > 0);
	ZN_TEST_ASSERT(gpu_data.get_cpu_generated_edit_block_count() == 0);
	ZN_TEST_ASSERT(cpu_data.get_gpu_generated_edit_block_count() == 0);
	ZN_TEST_ASSERT(cpu_data.get_cpu_generated_edit_block_count() > 0);

	const unsigned int block_size = cpu_data.get_block_size();
	unsigned int compared_columns = 0;
	for (unsigned int lod_index = 0; lod_index < lod_count; ++lod_index) {
		const Box3i blocks_box = box.downscaled(block_size << lod_index);
		for (int bz = blocks_box.position.z; bz < blocks_box.position.z + blocks_box.size.z; ++bz) {
			for (int bx = blocks_box.position.x; bx < blocks_box.position.x + blocks_box.size.x; ++bx) {
				StdVector<std::shared_ptr<VoxelBuffer>> cpu_column;
				StdVector<std::shared_ptr<VoxelBuffer>> gpu_column;
				for (int by = blocks_box.position.y; by < blocks_box.position.y + blocks_box.size.y; ++by) {
					std::shared_ptr<VoxelBuffer> cpu_block[1];
					std::shared_ptr<VoxelBuffer> gpu_block[1];
					cpu_data.get_blocks_with_voxel_data(Box3i(Vector3i(bx, by, bz), Vector3i(1, 1, 1)), lod_index, Span<std::shared_ptr<VoxelBuffer>>(cpu_block, 1));
					gpu_data.get_blocks_with_voxel_data(Box3i(Vector3i(bx, by, bz), Vector3i(1, 1, 1)), lod_index, Span<std::shared_ptr<VoxelBuffer>>(gpu_block, 1));
					ZN_TEST_ASSERT(cpu_block[0] != nullptr && gpu_block[0] != nullptr);
					cpu_column.push_back(cpu_block[0]);
					gpu_column.push_back(gpu_block[0]);
				}
				for (unsigned int x = 0; x < block_size; x += 3) {
					for (unsigned int z = 0; z < block_size; z += 3) {
						const float cpu_height = column_surface_height(cpu_column, x, z, lod_index);
						const float gpu_height = column_surface_height(gpu_column, x, z, lod_index);
						ZN_TEST_ASSERT(std::isnan(cpu_height) == std::isnan(gpu_height));
						if (!std::isnan(cpu_height)) {
							ZN_TEST_ASSERT(std::abs(cpu_height - gpu_height) <= 0.05f);
							++compared_columns;
						}
					}
				}
			}
		}
	}
	ZN_TEST_ASSERT(compared_columns > 0);
}

// Requirements: WRLD-08
void test_gpu_runner_drops_cancelled_tasks() {
	if (!has_rendering_device()) {
		ZN_PRINT_WARNING("No RenderingDevice, the GPU runner was not tested.");
		return;
	}
	VoxelEngine::get_singleton().try_initialize_gpu_features();
	ZN_TEST_ASSERT(wait_for([]() { return VoxelEngine::get_singleton().is_gpu_runner_usable(); }));

	std::atomic<unsigned int> prepared{ 0 };
	std::atomic<unsigned int> destroyed{ 0 };
	for (unsigned int i = 0; i < 5; ++i) {
		VoxelEngine::get_singleton().push_gpu_task(ZN_NEW(CancelledGPUTask(prepared, destroyed)));
	}
	ZN_TEST_ASSERT(wait_for([&destroyed]() { return destroyed.load() == 5; }));
	ZN_TEST_ASSERT(prepared.load() == 0);
}

// Requirements: WRLD-08
void test_gpu_edit_generation_cancel_does_not_wait_for_queue() {
	if (!has_rendering_device()) {
		ZN_PRINT_WARNING("No RenderingDevice, edit generation cancellation was not tested.");
		return;
	}
	VoxelEngine::get_singleton().try_initialize_gpu_features();
	Ref<VoxelGeneratorGraph> generator = make_wavy_plane_generator();
	ZN_TEST_ASSERT(compile_block_shader(**generator));
	ZN_TEST_ASSERT(wait_for([]() { return VoxelEngine::get_singleton().is_gpu_runner_usable(); }));

	// Occupy the GPU runner so the edit's tasks stay queued behind it.
	BlockingGPUTask *blocker = ZN_NEW(BlockingGPUTask);
	VoxelEngine::get_singleton().push_gpu_task(blocker);
	ZN_TEST_ASSERT(wait_for([blocker]() { return blocker->prepare_entered.load(); }));

	const Vector3i block_size = Vector3iUtil::create(16);
	StdVector<GPUEditBlockRequest> requests;
	for (int i = 0; i < 4; ++i) {
		GPUEditBlockRequest request;
		request.origin_in_voxels = Vector3i(i * 16, 0, 0);
		request.voxels = make_shared_instance<VoxelBuffer>(VoxelBuffer::ALLOCATOR_POOL);
		request.voxels->create(block_size);
		requests.push_back(request);
	}

	GPUEditWaitRegistry registry;
	std::atomic<bool> returned{ false };
	std::atomic<unsigned int> gpu_blocks{ 0 };
	std::thread waiter([&]() {
		gpu_blocks = generate_edit_blocks_on_gpu(*generator.ptr(), nullptr, to_span(requests), block_size, registry);
		returned = true;
	});

	// The edit's tasks are queued behind the blocked runner, so the waiter cannot return by itself.
	ZN_TEST_ASSERT(wait_for([]() { return VoxelEngine::get_singleton().get_pending_gpu_tasks_count() >= 2; }));
	ZN_TEST_ASSERT(!returned.load());

	registry.cancel_all();

	ZN_TEST_ASSERT(wait_for([&returned]() { return returned.load(); }));
	waiter.join();
	ZN_TEST_ASSERT(gpu_blocks.load() == 0);
	for (const GPUEditBlockRequest &request : requests) {
		ZN_TEST_ASSERT(!request.generated);
	}

	// Let the runner continue: it drops the cancelled tasks without running them.
	blocker->release = true;
	ZN_TEST_ASSERT(wait_for([]() { return VoxelEngine::get_singleton().get_pending_gpu_tasks_count() == 0; }));
}

#if defined(VOXEL_ENABLE_MESH_SDF) && defined(VOXEL_ENABLE_MODIFIERS)

namespace {

// Largest allowed difference between the CPU and GPU stored SDF values, in int16 steps. The SDF channel is 16-bit with
// QUANTIZED_SDF_16_BITS_SCALE 0.002, so one step is 500 / 32767 world units (about 0.01526). Both paths compute the SDF
// from the same baked grid and each result is truncated to int16 on store, so the stored values may differ by one step
// where a float value lies near a step boundary. A difference of two steps or more is a defect, not rounding.
constexpr int MESH_MODIFIER_SDF_TOLERANCE_STEPS = 1;
// Only voxels this close to the surface are compared, which is where the modifier shape matters.
constexpr float MESH_MODIFIER_NEAR_SURFACE_BAND = 2.f;

// Appends a triangle, flipping its winding when its normal does not point along `desired_normal`.
void push_oriented_triangle(
		PackedVector3Array &vertices,
		PackedInt32Array &indices,
		Vector3 a,
		Vector3 b,
		Vector3 c,
		const Vector3 desired_normal
) {
	if ((b - a).cross(c - a).dot(desired_normal) < 0.f) {
		const Vector3 tmp = b;
		b = c;
		c = tmp;
	}
	const int base = vertices.size();
	vertices.push_back(a);
	vertices.push_back(b);
	vertices.push_back(c);
	indices.push_back(base);
	indices.push_back(base + 1);
	indices.push_back(base + 2);
}

// Baked SDF of a closed L-shaped prism. The horizontal arm spans x in [0, 5] and y in [0, 1]; the vertical arm spans
// x in [0, 1] and y in [0, 3]. The top height differs per corner, so the arms differ in length, width and height, and
// swapping X and Y or flipping an axis changes the shape.
Ref<VoxelMeshSDF> make_l_shape_mesh_sdf() {
	const Vector2 poly[6] = { Vector2(0, 0), Vector2(5, 0), Vector2(5, 1), Vector2(1, 1), Vector2(1, 3), Vector2(0, 3) };
	const float top[6] = { 2.f, 2.f, 2.f, 3.f, 3.f, 2.f };
	const float z_bottom = 0.f;

	PackedVector3Array vertices;
	PackedInt32Array indices;
	// The polygon is counter-clockwise, so the outward normal of an edge is its right-hand side.
	for (int k = 1; k < 5; ++k) {
		push_oriented_triangle(
				vertices,
				indices,
				Vector3(poly[0].x, poly[0].y, top[0]),
				Vector3(poly[k].x, poly[k].y, top[k]),
				Vector3(poly[k + 1].x, poly[k + 1].y, top[k + 1]),
				Vector3(0, 0, 1)
		);
		push_oriented_triangle(
				vertices,
				indices,
				Vector3(poly[0].x, poly[0].y, z_bottom),
				Vector3(poly[k].x, poly[k].y, z_bottom),
				Vector3(poly[k + 1].x, poly[k + 1].y, z_bottom),
				Vector3(0, 0, -1)
		);
	}
	for (int i = 0; i < 6; ++i) {
		const Vector2 a = poly[i];
		const Vector2 b = poly[(i + 1) % 6];
		const Vector2 d = b - a;
		const Vector3 outward(d.y, -d.x, 0.f);
		const Vector3 a0(a.x, a.y, z_bottom);
		const Vector3 b0(b.x, b.y, z_bottom);
		const Vector3 a1(a.x, a.y, top[i]);
		const Vector3 b1(b.x, b.y, top[(i + 1) % 6]);
		push_oriented_triangle(vertices, indices, a0, b0, b1, outward);
		push_oriented_triangle(vertices, indices, a0, b1, a1, outward);
	}
	Array arrays;
	arrays.resize(Mesh::ARRAY_MAX);
	arrays[Mesh::ARRAY_VERTEX] = vertices;
	arrays[Mesh::ARRAY_INDEX] = indices;
	Ref<ArrayMesh> mesh;
	mesh.instantiate();
	mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, arrays);

	Ref<VoxelMeshSDF> mesh_sdf;
	mesh_sdf.instantiate();
	mesh_sdf->set_mesh(mesh);
	mesh_sdf->set_cell_count(32);
	mesh_sdf->bake();
	ZN_TEST_ASSERT(mesh_sdf->is_baked());
	return mesh_sdf;
}

// Translated, rotated and scaled, so the modifier overlaps the wavy-plane surface near the origin. A negative scale
// component mirrors the modifier, which makes the basis determinant negative.
Transform3D make_mesh_modifier_transform(const Vector3 scale = Vector3(2, 2, 2)) {
	return Transform3D(Basis(Vector3(0, 1, 0), 0.7f).scaled(scale), Vector3(-6, -2, 4));
}

void setup_terrain(VoxelData &data, const Ref<VoxelGeneratorGraph> &generator, const bool gpu) {
	data.set_bounds(Box3i(Vector3iUtil::create(-5000), Vector3iUtil::create(10000)));
	data.set_streaming_enabled(false);
	data.set_generator(generator);
	data.set_gpu_edit_generation(gpu);
}

uint32_t add_mesh_modifier(
		VoxelData &data,
		const Ref<VoxelMeshSDF> &mesh_sdf,
		const VoxelModifierSdf::Operation op,
		const float isolevel,
		const Transform3D &transform = make_mesh_modifier_transform()
) {
	VoxelModifierStack &stack = data.get_modifiers();
	const uint32_t id = stack.allocate_id();
	VoxelModifierMesh *modifier = stack.add_modifier<VoxelModifierMesh>(id);
	modifier->set_mesh_sdf(mesh_sdf);
	modifier->set_operation(op);
	modifier->set_isolevel(isolevel);
	modifier->set_transform(transform);
	return id;
}

// Generates `box` on the GPU path of `data`, and checks that exactly `expected_blocks` blocks came from the GPU.
void generate_on_gpu(VoxelData &data, const Box3i box, const uint64_t expected_blocks) {
	const uint64_t gpu_before = data.get_gpu_generated_edit_block_count();
	data.pre_generate_box(box);
	ZN_TEST_ASSERT(data.get_gpu_generated_edit_block_count() - gpu_before == expected_blocks);
}

int floor_div(const int a, const int b) {
	return a >= 0 ? a / b : -((-a + b - 1) / b);
}

// Number of blocks of `block_size` voxels, aligned to the origin, that overlap `box`.
uint64_t count_blocks_overlapping(const Box3i box, const int block_size) {
	const Vector3i last = box.position + box.size - Vector3i(1, 1, 1);
	const Vector3i first_block(
			floor_div(box.position.x, block_size), floor_div(box.position.y, block_size), floor_div(box.position.z, block_size)
	);
	const Vector3i last_block(floor_div(last.x, block_size), floor_div(last.y, block_size), floor_div(last.z, block_size));
	const Vector3i count = last_block - first_block + Vector3i(1, 1, 1);
	return uint64_t(count.x) * uint64_t(count.y) * uint64_t(count.z);
}

// Reads the SDF of a voxel from the block that holds it. `VoxelData::get_voxel_f` would return the far default for
// blocks stored without voxel data, so the blocks are fetched directly.
struct GeneratedSdf {
	// The stored int16 value, in steps of the 16-bit SDF encoding.
	int step = 0;
	// The same value decoded to world units.
	float value = 0.f;
};

GeneratedSdf read_generated_sdf(VoxelData &data, const Vector3i pos) {
	const int block_size = int(data.get_block_size());
	const Vector3i block_pos(floor_div(pos.x, block_size), floor_div(pos.y, block_size), floor_div(pos.z, block_size));
	const Vector3i local = pos - block_pos * block_size;
	std::shared_ptr<VoxelBuffer> block[1];
	data.get_blocks_with_voxel_data(Box3i(block_pos, Vector3i(1, 1, 1)), 0, Span<std::shared_ptr<VoxelBuffer>>(block, 1));
	ZN_TEST_ASSERT(block[0] != nullptr);
	ZN_TEST_ASSERT(block[0]->get_channel_depth(VoxelBuffer::CHANNEL_SDF) == VoxelBuffer::DEPTH_16_BIT);
	GeneratedSdf sdf;
	sdf.step = int16_t(uint16_t(block[0]->get_voxel(local.x, local.y, local.z, VoxelBuffer::CHANNEL_SDF)));
	sdf.value = block[0]->get_voxel_f(local.x, local.y, local.z, VoxelBuffer::CHANNEL_SDF);
	return sdf;
}

struct SdfComparison {
	// Largest difference between the stored int16 values of compared voxels, in steps.
	int max_step_error = 0;
	unsigned int compared = 0;
	// Voxels where the stored values disagree on sign and at least one is more than one step from zero. A disagreement
	// with both values within one step of zero is rounding at the surface and is not counted.
	unsigned int sign_mismatches = 0;
};

// Compares the SDF of `box` between `cpu` (generated on the CPU) and `gpu` (generated on the GPU), voxel by voxel near
// the surface. Both must already have their GPU/CPU generation settings as intended.
SdfComparison compare_generated_sdf(VoxelData &cpu, VoxelData &gpu, const Box3i box) {
	cpu.pre_generate_box(box);
	generate_on_gpu(gpu, box, count_blocks_overlapping(box, int(gpu.get_block_size())));
	ZN_TEST_ASSERT(cpu.get_gpu_generated_edit_block_count() == 0);

	SdfComparison result;
	Vector3i pos;
	for (pos.z = box.position.z; pos.z < box.position.z + box.size.z; ++pos.z) {
		for (pos.y = box.position.y; pos.y < box.position.y + box.size.y; ++pos.y) {
			for (pos.x = box.position.x; pos.x < box.position.x + box.size.x; ++pos.x) {
				const GeneratedSdf cpu_sd = read_generated_sdf(cpu, pos);
				const GeneratedSdf gpu_sd = read_generated_sdf(gpu, pos);
				if (Math::abs(cpu_sd.value) > MESH_MODIFIER_NEAR_SURFACE_BAND &&
						Math::abs(gpu_sd.value) > MESH_MODIFIER_NEAR_SURFACE_BAND) {
					continue;
				}
				++result.compared;
				const int error = cpu_sd.step > gpu_sd.step ? cpu_sd.step - gpu_sd.step : gpu_sd.step - cpu_sd.step;
				if (error > result.max_step_error) {
					result.max_step_error = error;
				}
				const bool sign_differs = (cpu_sd.step < 0) != (gpu_sd.step < 0);
				const bool beyond_one_step = cpu_sd.step > 1 || cpu_sd.step < -1 || gpu_sd.step > 1 || gpu_sd.step < -1;
				if (sign_differs && beyond_one_step) {
					++result.sign_mismatches;
				}
			}
		}
	}
	return result;
}

// Counts voxels of `box` where `a` is more than `tolerance_steps` above `b`, in stored int16 steps.
unsigned int count_steps_above(VoxelData &a, VoxelData &b, const Box3i box, const int tolerance_steps) {
	unsigned int count = 0;
	Vector3i pos;
	for (pos.z = box.position.z; pos.z < box.position.z + box.size.z; ++pos.z) {
		for (pos.y = box.position.y; pos.y < box.position.y + box.size.y; ++pos.y) {
			for (pos.x = box.position.x; pos.x < box.position.x + box.size.x; ++pos.x) {
				if (read_generated_sdf(a, pos).step > read_generated_sdf(b, pos).step + tolerance_steps) {
					++count;
				}
			}
		}
	}
	return count;
}

unsigned int count_sign_mismatches(VoxelData &a, VoxelData &b, const Box3i box) {
	unsigned int count = 0;
	Vector3i pos;
	for (pos.z = box.position.z; pos.z < box.position.z + box.size.z; ++pos.z) {
		for (pos.y = box.position.y; pos.y < box.position.y + box.size.y; ++pos.y) {
			for (pos.x = box.position.x; pos.x < box.position.x + box.size.x; ++pos.x) {
				const float sd_a = read_generated_sdf(a, pos).value;
				const float sd_b = read_generated_sdf(b, pos).value;
				if ((sd_a < 0.f) != (sd_b < 0.f)) {
					++count;
				}
			}
		}
	}
	return count;
}

} // namespace

// Requirements: WRLD-11, WRLD-21, WRLD-08
void test_gpu_edit_generation_mesh_modifier_matches_cpu() {
	if (!has_rendering_device()) {
		ZN_PRINT_WARNING("No RenderingDevice, GPU mesh modifier parity was not tested.");
		return;
	}
	VoxelEngine::get_singleton().try_initialize_gpu_features();
	Ref<VoxelGeneratorGraph> generator = make_wavy_plane_generator();
	ZN_TEST_ASSERT(compile_block_shader(**generator));
	ZN_TEST_ASSERT(wait_for([]() { return VoxelEngine::get_singleton().is_gpu_runner_usable(); }));
	const Ref<VoxelMeshSDF> mesh_sdf = make_l_shape_mesh_sdf();

	const Box3i box(Vector3i(-16, -16, -16), Vector3i(32, 32, 32));
	const Box3i box_lower(Vector3i(-16, -16, -16), Vector3i(32, 32, 16));
	const Box3i box_upper(Vector3i(-16, -16, 0), Vector3i(32, 32, 16));

	// Each case uses fresh terrains so that blocks are generated by the path under test.
	struct Case {
		const char *name;
		VoxelModifierSdf::Operation op;
		float isolevel;
		Transform3D transform;
	};
	const Case cases[] = {
		{ "add", VoxelModifierSdf::OP_ADD, 0.f, make_mesh_modifier_transform() },
		{ "subtract", VoxelModifierSdf::OP_SUBTRACT, 0.f, make_mesh_modifier_transform() },
		{ "add with isolevel", VoxelModifierSdf::OP_ADD, 0.75f, make_mesh_modifier_transform() },
		// A mirrored modifier has a negative basis determinant, so Basis::get_scale() has negative components.
		{ "add mirrored", VoxelModifierSdf::OP_ADD, 0.f, make_mesh_modifier_transform(Vector3(-2, 2, 2)) },
	};
	for (const Case &c : cases) {
		VoxelData cpu;
		VoxelData gpu;
		VoxelData plain;
		setup_terrain(cpu, generator, false);
		setup_terrain(gpu, generator, true);
		setup_terrain(plain, generator, false);
		add_mesh_modifier(cpu, mesh_sdf, c.op, c.isolevel, c.transform);
		add_mesh_modifier(gpu, mesh_sdf, c.op, c.isolevel, c.transform);

		const SdfComparison result = compare_generated_sdf(cpu, gpu, box);
		::print_line("GPU parity case", c.name, "max step error", int(result.max_step_error), "compared", int(result.compared), "sign mismatches", int(result.sign_mismatches));
		ZN_TEST_ASSERT_MSG(result.compared > 0, c.name);
		ZN_TEST_ASSERT_MSG(result.max_step_error <= MESH_MODIFIER_SDF_TOLERANCE_STEPS, c.name);
		ZN_TEST_ASSERT_MSG(result.sign_mismatches == 0, c.name);

		// The modifier must change the result, otherwise the comparison above proves nothing.
		plain.pre_generate_box(box);
		ZN_TEST_ASSERT_MSG(count_sign_mismatches(plain, cpu, box) > 0, c.name);

		// A union with a negative-determinant (mirrored) modifier must never raise the SDF above the plain terrain,
		// and the point inside the modifier's horizontal arm must be inside the surface on both paths.
		if (c.op == VoxelModifierSdf::OP_ADD && c.transform.basis.determinant() < 0.f) {
			ZN_TEST_ASSERT_MSG(count_steps_above(cpu, plain, box, 1) == 0, c.name);
			ZN_TEST_ASSERT_MSG(count_steps_above(gpu, plain, box, 1) == 0, c.name);
			const Vector3 inside_world = c.transform.xform(Vector3(2.5f, 0.5f, 1.f));
			const Vector3i inside_voxel(
					int(Math::floor(inside_world.x)), int(Math::floor(inside_world.y)), int(Math::floor(inside_world.z))
			);
			ZN_TEST_ASSERT_MSG(read_generated_sdf(cpu, inside_voxel).step < 0, c.name);
			ZN_TEST_ASSERT_MSG(read_generated_sdf(gpu, inside_voxel).step < 0, c.name);
		}
	}

	// Isolevel changed after the first GPU upload: the next GPU generation must use the new isolevel.
	{
		VoxelData cpu;
		VoxelData gpu;
		setup_terrain(cpu, generator, false);
		setup_terrain(gpu, generator, true);
		const uint32_t id = add_mesh_modifier(gpu, mesh_sdf, VoxelModifierSdf::OP_ADD, 0.f);
		generate_on_gpu(gpu, box_lower, 4);
		static_cast<VoxelModifierMesh *>(gpu.get_modifiers().get_modifier(id))->set_isolevel(0.75f);

		add_mesh_modifier(cpu, mesh_sdf, VoxelModifierSdf::OP_ADD, 0.75f);
		const SdfComparison result = compare_generated_sdf(cpu, gpu, box_upper);
		ZN_TEST_ASSERT_MSG(result.compared > 0, "isolevel changed");
		ZN_TEST_ASSERT_MSG(result.max_step_error <= MESH_MODIFIER_SDF_TOLERANCE_STEPS, "isolevel changed");
		ZN_TEST_ASSERT_MSG(result.sign_mismatches == 0, "isolevel changed");
	}

	// After remove_modifier, the GPU path must generate as if the modifier was never there.
	{
		VoxelData plain;
		VoxelData gpu;
		setup_terrain(plain, generator, false);
		setup_terrain(gpu, generator, true);
		const uint32_t id = add_mesh_modifier(gpu, mesh_sdf, VoxelModifierSdf::OP_ADD, 0.75f);
		generate_on_gpu(gpu, box_lower, 4);
		gpu.get_modifiers().remove_modifier(id);

		const SdfComparison result = compare_generated_sdf(plain, gpu, box_upper);
		ZN_TEST_ASSERT_MSG(result.compared > 0, "remove_modifier");
		ZN_TEST_ASSERT_MSG(result.max_step_error <= MESH_MODIFIER_SDF_TOLERANCE_STEPS, "remove_modifier");
		ZN_TEST_ASSERT_MSG(result.sign_mismatches == 0, "remove_modifier");
	}
}
#endif // VOXEL_ENABLE_MESH_SDF && VOXEL_ENABLE_MODIFIERS
#endif // VOXEL_ENABLE_GPU

} // namespace zylann::voxel::tests
