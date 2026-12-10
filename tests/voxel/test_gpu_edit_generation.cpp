#include "test_gpu_edit_generation.h"
#include "../../constants/voxel_constants.h"
#include "../../engine/gpu/gpu_task_runner.h"
#include "../../engine/voxel_engine.h"
#include "../../generators/gpu_edit_block_generation.h"
#include "../../generators/graph/voxel_generator_graph.h"
#include "../../generators/voxel_generator.h"
#include "../../storage/voxel_buffer.h"
#include "../../storage/voxel_data.h"
#include "../../util/containers/std_vector.h"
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

#endif // VOXEL_ENABLE_GPU

} // namespace zylann::voxel::tests
