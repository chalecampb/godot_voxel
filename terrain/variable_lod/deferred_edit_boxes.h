#ifndef VOXEL_DEFERRED_EDIT_BOXES_H
#define VOXEL_DEFERRED_EDIT_BOXES_H

#include "../../util/containers/std_vector.h"
#include "../../util/math/box3i.h"
#include "../../util/thread/mutex.h"

namespace zylann::voxel {

// Edit boxes reported from any thread and taken by the main thread.
class DeferredEditBoxes {
public:
	void push(const Box3i box) {}

	void take(StdVector<Box3i> &out) {}

	void clear() {}

private:
	StdVector<Box3i> _boxes;
	BinaryMutex _mutex;
};

} // namespace zylann::voxel

#endif // VOXEL_DEFERRED_EDIT_BOXES_H
