#include "test_voxel_data_lod_cascade.h"
#include "../../storage/voxel_buffer.h"
#include "../../storage/voxel_data.h"
#include "../../storage/voxel_data_block.h"
#include "../../util/containers/std_vector.h"
#include "../../util/testing/test_macros.h"
#include <cmath>
#include <memory>

namespace zylann::voxel::tests {

namespace {

VoxelFormat make_sdf_format() {
	VoxelFormat format;
	format.depths[VoxelBuffer::CHANNEL_SDF] = VoxelBuffer::DEPTH_32_BIT;
	return format;
}

std::shared_ptr<VoxelBuffer> make_block_voxels(const VoxelFormat &format, unsigned int block_size, float sdf) {
	std::shared_ptr<VoxelBuffer> voxels = std::make_shared<VoxelBuffer>(VoxelBuffer::ALLOCATOR_DEFAULT);
	voxels->create(block_size, block_size, block_size, &format);
	voxels->fill_f(sdf, VoxelBuffer::CHANNEL_SDF);
	return voxels;
}

// Streaming VoxelData with three LODs. No block is loaded yet.
void setup_streaming_data(VoxelData &data, const VoxelFormat &format) {
	data.set_format(format);
	data.set_lod_count(3);
	data.set_streaming_enabled(true);
}

void insert_block(VoxelData &data, Vector3i bpos, std::shared_ptr<VoxelBuffer> voxels, unsigned int lod_index) {
	VoxelDataBlock block(voxels, lod_index);
	ZN_TEST_ASSERT(data.try_set_block(bpos, block));
}

bool contains_location(const StdVector<VoxelData::BlockLocation> &locations, Vector3i bpos, unsigned int lod_index) {
	for (const VoxelData::BlockLocation &loc : locations) {
		if (loc.position == bpos && loc.lod_index == lod_index) {
			return true;
		}
	}
	return false;
}

// Tolerance for SDF values read back from voxel buffers.
bool is_near(float a, float b) {
	return std::abs(a - b) < 1e-3f;
}

// Reads an SDF value from a block that exists, without changing it. `has_voxels` tells whether the block had voxels.
// try_set_block only runs its action when the block already exists, so the placeholder block is never inserted.
float read_block_sdf(VoxelData &data, Vector3i bpos, unsigned int lod_index, Vector3i pos, bool &has_voxels) {
	float value = 0.f;
	has_voxels = false;
	VoxelDataBlock placeholder(lod_index);
	data.try_set_block(bpos, placeholder, [&value, &has_voxels, pos](VoxelDataBlock &existing, const VoxelDataBlock &) {
		has_voxels = existing.has_voxels();
		if (has_voxels) {
			value = existing.get_voxels_const().get_voxel_f(pos.x, pos.y, pos.z, VoxelBuffer::CHANNEL_SDF);
		}
	});
	return value;
}

} // namespace

// Requirements: fork test test_voxel_data_lod_cascade_defers_until_parent_loaded (NGP #1187 option a)
void test_voxel_data_lod_cascade_defers_until_parent_loaded() {
	const VoxelFormat format = make_sdf_format();
	VoxelData data;
	setup_streaming_data(data, format);
	const unsigned int block_size = data.get_block_size();
	const unsigned int half_size = block_size / 2;

	// Edited LOD0 block; LOD1 parent is not loaded yet.
	std::shared_ptr<VoxelBuffer> lod0_voxels = make_block_voxels(format, block_size, 1.f);
	insert_block(data, Vector3i(), lod0_voxels, 0);

	StdVector<VoxelData::BlockLocation> updated;
	StdVector<VoxelData::BlockLocation> resumed;
	const Vector3i modified[] = { Vector3i() };
	data.update_lods(Span<const Vector3i>(modified, 1), &updated, &resumed);
	ZN_TEST_ASSERT(!data.has_block(Vector3i(), 1));
	ZN_TEST_ASSERT(data.get_deferred_cascade_count() == 1);

	// Parent loads later. The deferred edit must reach its octant during the next update.
	std::shared_ptr<VoxelBuffer> lod1_voxels = make_block_voxels(format, block_size, -1.f);
	insert_block(data, Vector3i(), lod1_voxels, 1);

	updated.clear();
	resumed.clear();
	data.update_lods(Span<const Vector3i>(modified, 0), &updated, &resumed);

	ZN_TEST_ASSERT(is_near(lod1_voxels->get_voxel_f(0, 0, 0, VoxelBuffer::CHANNEL_SDF), 1.f));
	ZN_TEST_ASSERT(is_near(lod1_voxels->get_voxel_f(half_size - 1, half_size - 1, half_size - 1, VoxelBuffer::CHANNEL_SDF), 1.f));
	// Outside the octant nothing changes
	ZN_TEST_ASSERT(is_near(lod1_voxels->get_voxel_f(half_size, half_size, half_size, VoxelBuffer::CHANNEL_SDF), -1.f));
	// The late-updated parent is reported as a resumed block so its meshes can be refreshed
	ZN_TEST_ASSERT(contains_location(updated, Vector3i(), 1));
	ZN_TEST_ASSERT(contains_location(resumed, Vector3i(), 1));
	// The LOD0 entry is resumed. The LOD1 block now waits for its own parent at LOD2, which is not loaded.
	ZN_TEST_ASSERT(data.get_deferred_cascade_count() == 1);
}

// Requirements: fork test test_voxel_data_lod_cascade_reset_clears (NGP #1187 option a)
void test_voxel_data_lod_cascade_reset_clears() {
	const VoxelFormat format = make_sdf_format();
	VoxelData data;
	setup_streaming_data(data, format);
	const unsigned int block_size = data.get_block_size();

	std::shared_ptr<VoxelBuffer> lod0_voxels = make_block_voxels(format, block_size, 1.f);
	insert_block(data, Vector3i(), lod0_voxels, 0);

	const Vector3i modified[] = { Vector3i() };
	data.update_lods(Span<const Vector3i>(modified, 1), nullptr);
	ZN_TEST_ASSERT(data.get_deferred_cascade_count() == 1);

	data.reset_maps();
	ZN_TEST_ASSERT(data.get_deferred_cascade_count() == 0);
}

// Requirements: fork test test_voxel_data_lod_cascade_multiple_edits_collapse (NGP #1187 option a)
void test_voxel_data_lod_cascade_multiple_edits_collapse() {
	const VoxelFormat format = make_sdf_format();
	VoxelData data;
	setup_streaming_data(data, format);
	const unsigned int block_size = data.get_block_size();
	const unsigned int half_size = block_size / 2;

	std::shared_ptr<VoxelBuffer> lod0_voxels = make_block_voxels(format, block_size, 0.f);
	insert_block(data, Vector3i(), lod0_voxels, 0);

	const Vector3i modified[] = { Vector3i() };

	// First edit, parent still missing
	lod0_voxels->fill_f(1.f, VoxelBuffer::CHANNEL_SDF);
	data.update_lods(Span<const Vector3i>(modified, 1), nullptr);

	// Second edit on the same block, parent still missing
	lod0_voxels->fill_f(-0.5f, VoxelBuffer::CHANNEL_SDF);
	data.update_lods(Span<const Vector3i>(modified, 1), nullptr);

	std::shared_ptr<VoxelBuffer> lod1_voxels = make_block_voxels(format, block_size, 0.f);
	insert_block(data, Vector3i(), lod1_voxels, 1);
	data.update_lods(Span<const Vector3i>(modified, 0), nullptr);

	// The parent octant holds the final state of the source only
	ZN_TEST_ASSERT(is_near(lod1_voxels->get_voxel_f(0, 0, 0, VoxelBuffer::CHANNEL_SDF), -0.5f));
	ZN_TEST_ASSERT(is_near(lod1_voxels->get_voxel_f(half_size - 1, 0, 0, VoxelBuffer::CHANNEL_SDF), -0.5f));
	ZN_TEST_ASSERT(is_near(lod1_voxels->get_voxel_f(half_size, 0, 0, VoxelBuffer::CHANNEL_SDF), 0.f));
}

// Requirements: fork test test_voxel_data_lod_cascade_chain_to_lod2 (NGP #1187 option a)
void test_voxel_data_lod_cascade_chain_to_lod2() {
	const VoxelFormat format = make_sdf_format();
	VoxelData data;
	setup_streaming_data(data, format);
	const unsigned int block_size = data.get_block_size();
	const unsigned int half_size = block_size / 2;

	std::shared_ptr<VoxelBuffer> lod0_voxels = make_block_voxels(format, block_size, 1.f);
	insert_block(data, Vector3i(), lod0_voxels, 0);

	const Vector3i modified[] = { Vector3i() };
	data.update_lods(Span<const Vector3i>(modified, 1), nullptr);

	// LOD1 loads first. Its edited octant must cascade further, but LOD2 is still missing.
	std::shared_ptr<VoxelBuffer> lod1_voxels = make_block_voxels(format, block_size, -1.f);
	insert_block(data, Vector3i(), lod1_voxels, 1);
	data.update_lods(Span<const Vector3i>(modified, 0), nullptr);
	ZN_TEST_ASSERT(is_near(lod1_voxels->get_voxel_f(0, 0, 0, VoxelBuffer::CHANNEL_SDF), 1.f));
	ZN_TEST_ASSERT(!data.has_block(Vector3i(), 2));

	// LOD2 loads later. It must receive the cascaded LOD1 content.
	std::shared_ptr<VoxelBuffer> lod2_voxels = make_block_voxels(format, block_size, -1.f);
	insert_block(data, Vector3i(), lod2_voxels, 2);
	data.update_lods(Span<const Vector3i>(modified, 0), nullptr);

	ZN_TEST_ASSERT(is_near(lod2_voxels->get_voxel_f(0, 0, 0, VoxelBuffer::CHANNEL_SDF), 1.f));
	ZN_TEST_ASSERT(is_near(lod2_voxels->get_voxel_f(half_size, half_size, half_size, VoxelBuffer::CHANNEL_SDF), -1.f));
}

// Requirements: fork test test_voxel_data_lod_cascade_immediate_when_parent_loaded (NGP #1187 option a)
void test_voxel_data_lod_cascade_immediate_when_parent_loaded() {
	const VoxelFormat format = make_sdf_format();
	VoxelData data;
	setup_streaming_data(data, format);
	const unsigned int block_size = data.get_block_size();

	std::shared_ptr<VoxelBuffer> lod0_voxels = make_block_voxels(format, block_size, 1.f);
	insert_block(data, Vector3i(), lod0_voxels, 0);
	std::shared_ptr<VoxelBuffer> lod1_voxels = make_block_voxels(format, block_size, -1.f);
	insert_block(data, Vector3i(), lod1_voxels, 1);

	const Vector3i modified[] = { Vector3i() };
	StdVector<VoxelData::BlockLocation> updated;
	StdVector<VoxelData::BlockLocation> resumed;
	data.update_lods(Span<const Vector3i>(modified, 1), &updated, &resumed);

	// Loaded parent: cascaded on the first call, as before
	ZN_TEST_ASSERT(is_near(lod1_voxels->get_voxel_f(0, 0, 0, VoxelBuffer::CHANNEL_SDF), 1.f));
	ZN_TEST_ASSERT(contains_location(updated, Vector3i(), 1));
	// An ordinary edit is not a resumed cascade: nothing is reported for remeshing beyond the normal updated list
	ZN_TEST_ASSERT(resumed.size() == 0);
	// The LOD1 block cascaded into its loaded parent, but its own LOD2 parent is missing, so only that step is deferred
	ZN_TEST_ASSERT(data.get_deferred_cascade_count() == 1);
}

// Requirements: fork test test_voxel_data_lod_cascade_drops_entry_when_source_unloaded (NGP #1187 option a)
void test_voxel_data_lod_cascade_drops_entry_when_source_unloaded() {
	const VoxelFormat format = make_sdf_format();
	VoxelData data;
	setup_streaming_data(data, format);
	const unsigned int block_size = data.get_block_size();

	std::shared_ptr<VoxelBuffer> lod0_voxels = make_block_voxels(format, block_size, 1.f);
	insert_block(data, Vector3i(), lod0_voxels, 0);

	const Vector3i modified[] = { Vector3i() };
	data.update_lods(Span<const Vector3i>(modified, 1), nullptr);

	// The edited source unloads before its parent loads: nothing may be written later
	data.unload_blocks(Box3i(Vector3i(), Vector3i(1, 1, 1)), 0, nullptr);

	std::shared_ptr<VoxelBuffer> lod1_voxels = make_block_voxels(format, block_size, -1.f);
	insert_block(data, Vector3i(), lod1_voxels, 1);
	data.update_lods(Span<const Vector3i>(modified, 0), nullptr);

	ZN_TEST_ASSERT(is_near(lod1_voxels->get_voxel_f(0, 0, 0, VoxelBuffer::CHANNEL_SDF), -1.f));
	// The entry was dropped by the resume pass, not left behind
	ZN_TEST_ASSERT(data.get_deferred_cascade_count() == 0);
}

// Requirements: fork test test_voxel_data_lod_cascade_recascades_after_parent_unloaded (NGP #1187 option a)
void test_voxel_data_lod_cascade_recascades_after_parent_unloaded() {
	const VoxelFormat format = make_sdf_format();
	VoxelData data;
	setup_streaming_data(data, format);
	const unsigned int block_size = data.get_block_size();
	const unsigned int half_size = block_size / 2;

	std::shared_ptr<VoxelBuffer> lod0_voxels = make_block_voxels(format, block_size, 1.f);
	insert_block(data, Vector3i(), lod0_voxels, 0);
	const Vector3i modified[] = { Vector3i() };
	data.update_lods(Span<const Vector3i>(modified, 1), nullptr);
	ZN_TEST_ASSERT(data.get_deferred_cascade_count() == 1);

	// Parent loads: the deferred cascade resumes once
	std::shared_ptr<VoxelBuffer> lod1_voxels = make_block_voxels(format, block_size, -1.f);
	insert_block(data, Vector3i(), lod1_voxels, 1);
	StdVector<VoxelData::BlockLocation> resumed;
	data.update_lods(Span<const Vector3i>(modified, 0), nullptr, &resumed);
	ZN_TEST_ASSERT(is_near(lod1_voxels->get_voxel_f(0, 0, 0, VoxelBuffer::CHANNEL_SDF), 1.f));
	ZN_TEST_ASSERT(contains_location(resumed, Vector3i(), 1));
	// The LOD1 block now waits for its own LOD2 parent, which is not loaded
	ZN_TEST_ASSERT(data.get_deferred_cascade_count() == 1);

	// Parent unloads again, then the source is edited: the cascade must defer again rather than write to nothing
	data.unload_blocks(Box3i(Vector3i(), Vector3i(1, 1, 1)), 1, nullptr);
	ZN_TEST_ASSERT(!data.has_block(Vector3i(), 1));
	lod0_voxels->fill_f(2.f, VoxelBuffer::CHANNEL_SDF);
	data.update_lods(Span<const Vector3i>(modified, 1), nullptr);
	ZN_TEST_ASSERT(data.get_deferred_cascade_count() == 1);

	// Parent reloads: the new edit reaches it
	std::shared_ptr<VoxelBuffer> reloaded_lod1_voxels = make_block_voxels(format, block_size, -1.f);
	insert_block(data, Vector3i(), reloaded_lod1_voxels, 1);
	resumed.clear();
	data.update_lods(Span<const Vector3i>(modified, 0), nullptr, &resumed);
	ZN_TEST_ASSERT(is_near(reloaded_lod1_voxels->get_voxel_f(0, 0, 0, VoxelBuffer::CHANNEL_SDF), 2.f));
	ZN_TEST_ASSERT(is_near(reloaded_lod1_voxels->get_voxel_f(half_size, half_size, half_size, VoxelBuffer::CHANNEL_SDF), -1.f));
	ZN_TEST_ASSERT(contains_location(resumed, Vector3i(), 1));
	// Only the LOD1 block's own step to the missing LOD2 parent remains deferred
	ZN_TEST_ASSERT(data.get_deferred_cascade_count() == 1);
}

// Requirements: fork test test_voxel_data_lod_cascade_resumes_into_parent_without_voxels (NGP #1187 option a)
void test_voxel_data_lod_cascade_resumes_into_parent_without_voxels() {
	const VoxelFormat format = make_sdf_format();
	VoxelData data;
	setup_streaming_data(data, format);
	const unsigned int block_size = data.get_block_size();

	std::shared_ptr<VoxelBuffer> lod0_voxels = make_block_voxels(format, block_size, 1.f);
	insert_block(data, Vector3i(), lod0_voxels, 0);
	const Vector3i modified[] = { Vector3i() };
	data.update_lods(Span<const Vector3i>(modified, 1), nullptr);
	ZN_TEST_ASSERT(data.get_deferred_cascade_count() == 1);

	// The parent is loaded without voxels (generate-then-downscale path). The resumed cascade must generate them.
	VoxelDataBlock parent_without_voxels(1);
	ZN_TEST_ASSERT(data.try_set_block(Vector3i(), parent_without_voxels));
	StdVector<VoxelData::BlockLocation> resumed;
	data.update_lods(Span<const Vector3i>(modified, 0), nullptr, &resumed);

	// The LOD1 block cascaded into its generated voxels, and still waits for the missing LOD2 parent
	ZN_TEST_ASSERT(data.get_deferred_cascade_count() == 1);
	ZN_TEST_ASSERT(contains_location(resumed, Vector3i(), 1));
	bool has_voxels = false;
	const float value = read_block_sdf(data, Vector3i(), 1, Vector3i(0, 0, 0), has_voxels);
	ZN_TEST_ASSERT(has_voxels);
	ZN_TEST_ASSERT(is_near(value, 1.f));
}

// Requirements: fork test test_voxel_data_lod_cascade_drops_entry_when_source_reloaded_without_voxels (NGP #1187 option a)
void test_voxel_data_lod_cascade_drops_entry_when_source_reloaded_without_voxels() {
	const VoxelFormat format = make_sdf_format();
	VoxelData data;
	setup_streaming_data(data, format);
	const unsigned int block_size = data.get_block_size();

	std::shared_ptr<VoxelBuffer> lod0_voxels = make_block_voxels(format, block_size, 1.f);
	insert_block(data, Vector3i(), lod0_voxels, 0);
	const Vector3i modified[] = { Vector3i() };
	data.update_lods(Span<const Vector3i>(modified, 1), nullptr);
	ZN_TEST_ASSERT(data.get_deferred_cascade_count() == 1);

	// The source is unloaded, then reloaded without voxels before its parent loads
	data.unload_blocks(Box3i(Vector3i(), Vector3i(1, 1, 1)), 0, nullptr);
	VoxelDataBlock source_without_voxels(0);
	ZN_TEST_ASSERT(data.try_set_block(Vector3i(), source_without_voxels));

	std::shared_ptr<VoxelBuffer> lod1_voxels = make_block_voxels(format, block_size, -1.f);
	insert_block(data, Vector3i(), lod1_voxels, 1);
	StdVector<VoxelData::BlockLocation> resumed;
	data.update_lods(Span<const Vector3i>(modified, 0), nullptr, &resumed);

	// Nothing is cascaded from a block without voxels, and the entry is dropped rather than kept
	ZN_TEST_ASSERT(is_near(lod1_voxels->get_voxel_f(0, 0, 0, VoxelBuffer::CHANNEL_SDF), -1.f));
	ZN_TEST_ASSERT(resumed.size() == 0);
	ZN_TEST_ASSERT(data.get_deferred_cascade_count() == 0);
}

} // namespace zylann::voxel::tests
