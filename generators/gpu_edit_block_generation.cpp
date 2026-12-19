#include "gpu_edit_block_generation.h"

#ifdef VOXEL_ENABLE_GPU
#include "../engine/voxel_engine.h"
#include "../modifiers/voxel_modifier_stack.h"
#include "../storage/voxel_buffer.h"
#include "../util/math/conv.h"
#include "../util/memory/memory.h"
#include "../util/profiling.h"
#include "../util/tasks/threaded_task_runner.h"
#include "generate_block_gpu_task.h"
#include "generate_broad_block.h"
#include "voxel_generator.h"
#endif

namespace zylann::voxel {

void GPUEditWaitRegistry::add(const std::shared_ptr<GPUEditWait> &wait) {
	MutexLock mlock(_mutex);
	_waits.push_back(wait);
}

void GPUEditWaitRegistry::remove(const std::shared_ptr<GPUEditWait> &wait) {
	MutexLock mlock(_mutex);
	for (unsigned int i = 0; i < _waits.size(); ++i) {
		if (_waits[i] == wait) {
			_waits[i] = _waits.back();
			_waits.pop_back();
			return;
		}
	}
}

void GPUEditWaitRegistry::cancel_all() {
	MutexLock mlock(_mutex);
	for (const std::shared_ptr<GPUEditWait> &wait : _waits) {
		// The flag is set first: a woken waiter must see it, and the GPU runner drops the queued tasks that read it.
		wait->cancelled->store(true);
		wait->wake.post();
	}
}

#ifdef VOXEL_ENABLE_GPU

namespace {

struct BlockOutcome {
	std::atomic<bool> converted{ false };
};

// Receives the GPU result of one block, converts it on a voxel thread-pool thread and tells the waiter. The GPU runner
// deletes it without running it when the engine shuts down or the wait is cancelled; the destructor then releases the
// waiter all the same.
class EditBlockConsumer : public IGeneratingVoxelsThreadedTask {
public:
	EditBlockConsumer(
			std::shared_ptr<GPUEditWait> wait,
			std::shared_ptr<BlockOutcome> outcome,
			std::shared_ptr<VoxelBuffer> dst
	) :
			_wait(wait), _outcome(outcome), _dst(dst) {}

	~EditBlockConsumer() {
		finish();
	}

	void set_gpu_results(StdVector<GenerateBlockGPUTaskResult> &&results) override {
		_results = std::move(results);
	}

	void run(ThreadedTaskContext &ctx) override {
		if (_results.size() > 0) {
			GenerateBlockGPUTaskResult::convert_to_voxel_buffer(to_span(_results), *_dst);
			_outcome->converted.store(true);
		}
		finish();
	}

	const char *get_debug_name() const override {
		return "EditBlockConsumer";
	}

private:
	void finish() {
		if (!_finished) {
			_finished = true;
			// The buffer is shared with the waiter, which may have given up already. It is only read by the waiter
			// once `converted` is set, so a late conversion into an abandoned buffer is harmless.
			_wait->finished.fetch_add(1);
			_wait->wake.post();
		}
	}

	std::shared_ptr<GPUEditWait> _wait;
	std::shared_ptr<BlockOutcome> _outcome;
	std::shared_ptr<VoxelBuffer> _dst;
	StdVector<GenerateBlockGPUTaskResult> _results;
	bool _finished = false;
};

} // namespace

bool can_generate_edit_blocks_on_gpu(VoxelGenerator &generator) {
	if (!generator.supports_shaders()) {
		return false;
	}
	if (ThreadedTaskRunner::is_current_thread_pool_thread()) {
		return false;
	}
	if (!VoxelEngine::get_singleton().is_gpu_runner_usable()) {
		return false;
	}
	std::shared_ptr<ComputeShader> shader = generator.get_block_rendering_shader();
	if (shader == nullptr || !shader->is_compilation_complete() || !shader->is_compilation_successful()) {
		return false;
	}
	std::shared_ptr<VoxelGenerator::ShaderOutputs> outputs = generator.get_block_rendering_shader_outputs();
	return outputs != nullptr && outputs->outputs.size() > 0;
}

unsigned int generate_edit_blocks_on_gpu(
		VoxelGenerator &generator,
		const VoxelModifierStack *modifiers,
		Span<GPUEditBlockRequest> requests,
		Vector3i block_size,
		GPUEditWaitRegistry &registry
) {
	ZN_PROFILE_SCOPE();

	std::shared_ptr<ComputeShader> shader = generator.get_block_rendering_shader();
	std::shared_ptr<ComputeShaderParameters> params = generator.get_block_rendering_shader_parameters();
	std::shared_ptr<VoxelGenerator::ShaderOutputs> outputs = generator.get_block_rendering_shader_outputs();
	ZN_ASSERT_RETURN_V(shader != nullptr && outputs != nullptr, 0);

	std::shared_ptr<GPUEditWait> wait = std::make_shared<GPUEditWait>();
	StdVector<std::shared_ptr<BlockOutcome>> outcomes;
	outcomes.resize(requests.size());
	unsigned int pushed = 0;

	registry.add(wait);

	for (unsigned int i = 0; i < requests.size(); ++i) {
		GPUEditBlockRequest &req = requests[i];
		ZN_ASSERT_CONTINUE(req.voxels != nullptr);

		const AABB aabb_voxels(to_vec3(req.origin_in_voxels), to_vec3(block_size << req.lod_index));
		VoxelGenerator::VoxelQueryData query{ *req.voxels, req.origin_in_voxels, req.lod_index };
		if (generate_broad_block_if_unmodified(generator, query, modifiers, aabb_voxels)) {
			req.generated = true;
			continue;
		}

		std::shared_ptr<BlockOutcome> outcome = std::make_shared<BlockOutcome>();
		outcomes[i] = outcome;

		GenerateBlockGPUTask *gpu_task = ZN_NEW(GenerateBlockGPUTask);
		gpu_task->boxes_to_generate.push_back(Box3i(Vector3i(), block_size));
		gpu_task->generator_shader = shader;
		gpu_task->generator_shader_params = params;
		gpu_task->generator_shader_outputs = outputs;
		gpu_task->lod_index = req.lod_index;
		gpu_task->origin_in_voxels = req.origin_in_voxels;
		gpu_task->cancel_flag = wait->cancelled;
		gpu_task->consumer_task = ZN_NEW(EditBlockConsumer(wait, outcome, req.voxels));

#ifdef VOXEL_ENABLE_MODIFIERS
		if (modifiers != nullptr) {
			StdVector<VoxelModifier::ShaderData> modifiers_shader_data;
			modifiers->apply_for_gpu_rendering(modifiers_shader_data, aabb_voxels);
			gpu_task->modifiers = std::move(modifiers_shader_data);
		}
#endif

		VoxelEngine::get_singleton().push_gpu_task(gpu_task);
		++pushed;
	}

	{
		ZN_PROFILE_SCOPE_NAMED("Wait for GPU blocks");
		while (wait->finished.load() < pushed && !wait->cancelled->load()) {
			wait->wake.wait();
		}
	}
	registry.remove(wait);

	unsigned int gpu_blocks = 0;
	for (unsigned int i = 0; i < requests.size(); ++i) {
		if (outcomes[i] != nullptr && outcomes[i]->converted.load()) {
			requests[i].generated = true;
			requests[i].generated_on_gpu = true;
			++gpu_blocks;
		}
	}
	return gpu_blocks;
}

#endif // VOXEL_ENABLE_GPU

} // namespace zylann::voxel
