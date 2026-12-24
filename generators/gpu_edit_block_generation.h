#ifndef VOXEL_GPU_EDIT_BLOCK_GENERATION_H
#define VOXEL_GPU_EDIT_BLOCK_GENERATION_H

#include "../util/containers/span.h"
#include "../util/containers/std_vector.h"
#include "../util/math/vector3i.h"
#include "../util/thread/mutex.h"
#include "../util/thread/semaphore.h"

#include <atomic>
#include <cstdint>
#include <memory>

namespace zylann::voxel {

class VoxelBuffer;
class VoxelGenerator;
class VoxelModifierStack;

// Generating the base blocks an edit needs on the generator's GPU path, from a thread that may block (an edit worker
// such as the one running `VoxelData::pre_generate_box`).
//
// The caller stays authoritative: blocks that the GPU path did not produce are left with `generated == false` and the
// caller generates them on the CPU. That is what happens when the GPU path is unusable, when the engine shuts down
// while a block waits, and when the wait is cancelled.

// One call that is waiting for GPU blocks. Shared with the GPU tasks it queued, so it outlives the waiting call.
struct GPUEditWait {
	// Posted when a block finished, and when the wait is cancelled.
	Semaphore wake;
	std::atomic<unsigned int> finished{ 0 };
	// Also read by the queued GPU tasks, which the GPU runner drops without running once it is set.
	std::shared_ptr<std::atomic<bool>> cancelled = std::make_shared<std::atomic<bool>>(false);
};

// The calls currently waiting on the GPU for one terrain's data. `cancel_all` wakes them (a terrain leaving the tree
// must not wait for the GPU queue behind it) and makes the GPU runner drop their queued tasks.
class GPUEditWaitRegistry {
public:
	void add(const std::shared_ptr<GPUEditWait> &wait);
	void remove(const std::shared_ptr<GPUEditWait> &wait);
	void cancel_all();

private:
	BinaryMutex _mutex;
	StdVector<std::shared_ptr<GPUEditWait>> _waits;
};

struct GPUEditBlockRequest {
	Vector3i origin_in_voxels;
	uint32_t lod_index = 0;
	// Allocated and sized by the caller. Only written when `generated` ends up true.
	std::shared_ptr<VoxelBuffer> voxels;
	// Out: the block holds valid voxels. When false, the buffer must be discarded and the block generated elsewhere.
	bool generated = false;
	// Out: `generated` came from the GPU (as opposed to the generator's broad-phase shortcut).
	bool generated_on_gpu = false;
};

// Whether `generate_edit_blocks_on_gpu` can currently run: the generator has a compiled block shader, the GPU task
// runner has a live device, and the calling thread is not a voxel thread-pool thread (those convert the results, so
// waiting on one could deadlock).
bool can_generate_edit_blocks_on_gpu(VoxelGenerator &generator);

// Blocks until every block of `requests` is generated, the engine drops its tasks, or `registry.cancel_all()` runs.
// Returns the number of blocks generated on the GPU.
unsigned int generate_edit_blocks_on_gpu(
		VoxelGenerator &generator,
		const VoxelModifierStack *modifiers,
		Span<GPUEditBlockRequest> requests,
		Vector3i block_size,
		GPUEditWaitRegistry &registry
);

} // namespace zylann::voxel

#endif // VOXEL_GPU_EDIT_BLOCK_GENERATION_H
