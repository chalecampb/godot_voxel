#include "test_deferred_edit_boxes.h"
#include "../../terrain/variable_lod/deferred_edit_boxes.h"
#include "../../util/testing/test_macros.h"
#include "../../util/thread/thread.h"

namespace zylann::voxel::tests {

void test_deferred_edit_boxes() {
	const Box3i box_a(Vector3i(1, 2, 3), Vector3i(4, 4, 4));
	const Box3i box_b(Vector3i(-5, 6, -7), Vector3i(2, 2, 2));
	const Box3i unrelated_box(Vector3i(100, 100, 100), Vector3i(1, 1, 1));

	DeferredEditBoxes boxes;
	boxes.push(box_a);

	struct PushArgs {
		DeferredEditBoxes &boxes;
		Box3i box;
	};
	PushArgs args{ boxes, box_b };

	Thread thread;
	thread.start(
			[](void *userdata) {
				PushArgs &push_args = *static_cast<PushArgs *>(userdata);
				push_args.boxes.push(push_args.box);
			},
			&args
	);
	thread.wait_to_finish();

	StdVector<Box3i> taken;
	taken.push_back(unrelated_box);
	boxes.take(taken);
	ZN_TEST_ASSERT(taken.size() == 2);
	ZN_TEST_ASSERT(taken[0].position == box_a.position);
	ZN_TEST_ASSERT(taken[1].position == box_b.position);

	boxes.take(taken);
	ZN_TEST_ASSERT(taken.size() == 0);

	boxes.push(box_a);
	boxes.clear();
	boxes.take(taken);
	ZN_TEST_ASSERT(taken.size() == 0);
}

} // namespace zylann::voxel::tests
