#ifndef VOXEL_GRAPH_NODE_SAMPLED_RANGE_2D_H
#define VOXEL_GRAPH_NODE_SAMPLED_RANGE_2D_H

#include "../../../util/containers/std_vector.h"
#include "../../../util/godot/core/string.h"
#include "../../../util/profiling.h"
#include "../node_type_db.h"
#include "../voxel_graph_compiler.h"
#include <cmath>

namespace zylann::voxel::pg {

// Compiled data of one SampledRange2D node. Read-only after compilation: every thread has its own working memory.
struct SampledRange2DProgram {
	// Positions of the node's ports
	enum Source { SOURCE_X = 0, SOURCE_Z = 1, SOURCE_Y = 2, SOURCE_COUNT = 3 };

	// Samples are computed in chunks, so memory does not grow with the size of the queried box
	static constexpr unsigned int CHUNK_SIZE = 256;

	Runtime runtime;
	// For each input of the inner function, the node port feeding it
	uint8_t input_sources[SOURCE_COUNT] = { 0, 0, 0 };
	unsigned int input_count = 0;
	bool uses_y = false;
	float sample_spacing = 2.f;
	float margin = 4.f;
	float max_box_size = 128.f;

	struct Scratch {
		Runtime::State state;
		Runtime::ExecutionMap execution_map;
		StdVector<float> x;
		StdVector<float> z;
		StdVector<float> y;
		StdVector<float> out;
	};

	static Scratch &get_tls_scratch() {
		static thread_local Scratch scratch;
		return scratch;
	}

	void get_inner_intervals(const math::Interval *node_intervals, math::Interval *out) const {
		for (unsigned int i = 0; i < input_count; ++i) {
			out[i] = node_intervals[input_sources[i]];
		}
	}

	// Runs the inner function exactly. `bounds`, one per port, must contain the values if not null: operations which
	// cannot contribute within them are then skipped, without changing results.
	void evaluate(
			Scratch &scratch,
			const float *const *values,
			const math::Interval *bounds,
			unsigned int count,
			unsigned int lod,
			float *out
	) const {
		runtime.prepare_state(scratch.state, count, false);
		scratch.state.set_lod(lod);

		const Runtime::ExecutionMap *execution_map = nullptr;
		if (bounds != nullptr) {
			math::Interval inner_bounds[SOURCE_COUNT];
			get_inner_intervals(bounds, inner_bounds);
			runtime.analyze_range(scratch.state, Span<const math::Interval>(inner_bounds, input_count));
			// The optimized map does not write an output which is constant within the bounds (it would keep the
			// values of a previous batch), so such a batch runs in full.
			if (!scratch.state.get_range(runtime.get_output_info(0).buffer_address).is_single_value()) {
				runtime.generate_optimized_execution_map(scratch.state, scratch.execution_map, false);
				execution_map = &scratch.execution_map;
			}
		}

		Span<const float> inputs[SOURCE_COUNT];
		for (unsigned int i = 0; i < input_count; ++i) {
			inputs[i] = Span<const float>(values[input_sources[i]], count);
		}
		runtime.generate_set(scratch.state, Span<const Span<const float>>(inputs, input_count), false, execution_map);

		const Runtime::Buffer &result = scratch.state.get_buffer(runtime.get_output_info(0).buffer_address);
		for (unsigned int i = 0; i < count; ++i) {
			out[i] = result.data[i];
		}
	}

	// Minimum and maximum of the function sampled over the box, edges included, with samples at most
	// `sample_spacing` apart. When the function reads Y, it is sampled at both ends of its interval only.
	// Returns false when the box cannot be sampled: non-finite bounds or values, or too large a box.
	bool try_sample_range(const math::Interval *box, unsigned int lod, math::Interval &out_range) const {
		const math::Interval x = box[SOURCE_X];
		const math::Interval z = box[SOURCE_Z];
		const math::Interval y = box[SOURCE_Y];
		if (!std::isfinite(x.min) || !std::isfinite(x.max) || !std::isfinite(z.min) || !std::isfinite(z.max) ||
			(uses_y && (!std::isfinite(y.min) || !std::isfinite(y.max)))) {
			return false;
		}
		const double width = double(x.max) - double(x.min);
		const double depth = double(z.max) - double(z.min);
		if (!(width >= 0.0 && width <= max_box_size && depth >= 0.0 && depth <= max_box_size)) {
			return false;
		}

		const unsigned int count_x = static_cast<unsigned int>(std::ceil(width / sample_spacing)) + 1;
		const unsigned int count_z = static_cast<unsigned int>(std::ceil(depth / sample_spacing)) + 1;
		const unsigned int count = count_x * count_z;

		const float y_ends[2] = { static_cast<float>(y.min), static_cast<float>(y.max) };
		const unsigned int y_count = uses_y && y_ends[0] != y_ends[1] ? 2 : 1;

		Scratch &scratch = get_tls_scratch();
		scratch.x.resize(CHUNK_SIZE);
		scratch.z.resize(CHUNK_SIZE);
		scratch.y.resize(CHUNK_SIZE);
		scratch.out.resize(CHUNK_SIZE);

		float lowest = INFINITY;
		float highest = -INFINITY;

		for (unsigned int y_index = 0; y_index < y_count; ++y_index) {
			for (unsigned int begin = 0; begin < count; begin += CHUNK_SIZE) {
				const unsigned int n = count - begin < CHUNK_SIZE ? count - begin : CHUNK_SIZE;
				for (unsigned int i = 0; i < n; ++i) {
					const unsigned int ix = (begin + i) % count_x;
					const unsigned int iz = (begin + i) / count_x;
					scratch.x[i] = ix + 1 == count_x ? float(x.max) : float(x.min + width * ix / (count_x - 1));
					scratch.z[i] = iz + 1 == count_z ? float(z.max) : float(z.min + depth * iz / (count_z - 1));
					scratch.y[i] = y_ends[y_index];
				}
				const float *values[SOURCE_COUNT] = { scratch.x.data(), scratch.z.data(), scratch.y.data() };
				math::Interval bounds[SOURCE_COUNT] = { x, z, math::Interval::from_single_value(y_ends[y_index]) };
				evaluate(scratch, values, bounds, n, lod, scratch.out.data());
				for (unsigned int i = 0; i < n; ++i) {
					const float v = scratch.out[i];
					if (!std::isfinite(v)) {
						return false;
					}
					lowest = v < lowest ? v : lowest;
					highest = v > highest ? v : highest;
				}
			}
		}

		out_range = math::Interval(lowest - margin, highest + margin);
		return true;
	}
};

struct SampledRange2DParams {
	SampledRange2DProgram *program;
};

inline void compile_sampled_range_2d(CompileContext &ctx) {
	Ref<VoxelGraphFunction> func = ctx.get_param(0);
	const float sample_spacing = ctx.get_param(1).operator float();
	const float margin = ctx.get_param(2).operator float();
	const float max_box_size = ctx.get_param(3).operator float();

	const char *problem = validate_sampled_range_2d(func, sample_spacing, margin, max_box_size);
	if (problem != nullptr) {
		ctx.make_error(String("SampledRange2D: ") + problem);
		return;
	}

	const NodeTypeDB &type_db = NodeTypeDB::get_singleton();
	const Span<const VoxelGraphFunction::Port> input_defs = func->get_input_definitions();

	ProgramGraph expanded;
	const CompilationResult expand_result =
			expand_graph(func->get_graph(), expanded, input_defs, nullptr, type_db, nullptr, false);
	if (!expand_result.success) {
		ctx.make_error(String("SampledRange2D subgraph: {0} (inner node {1})")
							   .format(varray(expand_result.message, expand_result.node_id)));
		return;
	}
	const char *inner_problem = validate_sampled_range_2d_contents(**func, expanded, type_db);
	if (inner_problem != nullptr) {
		ctx.make_error(String("SampledRange2D: ") + inner_problem);
		return;
	}

	SampledRange2DProgram *program = ZN_NEW(SampledRange2DProgram);
	program->sample_spacing = sample_spacing;
	program->margin = margin;
	program->max_box_size = max_box_size;
	const CompilationResult compile_result = program->runtime.compile(**func, false);
	if (!compile_result.success) {
		ZN_DELETE(program);
		ctx.make_error(String("SampledRange2D subgraph: {0} (inner node {1})")
							   .format(varray(compile_result.message, compile_result.node_id)));
		return;
	}
	if (program->runtime.get_input_count() != input_defs.size() || program->runtime.get_output_count() != 1) {
		ZN_DELETE(program);
		ctx.make_error("SampledRange2D: unexpected inputs or outputs after compiling the function");
		return;
	}
	program->input_count = input_defs.size();
	for (unsigned int i = 0; i < program->input_count; ++i) {
		program->input_sources[i] = get_sampled_range_2d_port(input_defs[i].type);
		program->uses_y = program->uses_y || input_defs[i].type == VoxelGraphFunction::NODE_INPUT_Y;
	}

	ctx.add_delete_cleanup(program);
	ctx.set_params(SampledRange2DParams{ program });
}

inline void register_sampled_range_2d_nodes(Span<NodeType> types) {
	using namespace math;

	NodeType &t = types[VoxelGraphFunction::NODE_SAMPLED_RANGE_2D];
	t.name = "SampledRange2D";
	t.category = CATEGORY_GENERATE;
	t.inputs.push_back(NodeType::Port("x", 0.f, VoxelGraphFunction::AUTO_CONNECT_X));
	t.inputs.push_back(NodeType::Port("z", 0.f, VoxelGraphFunction::AUTO_CONNECT_Z));
	t.inputs.push_back(NodeType::Port("y", 0.f));
	t.outputs.push_back(NodeType::Port("out"));

	NodeType::Param func_param("function", VoxelGraphFunction::get_class_static(), nullptr);
	t.params.push_back(func_param);
	t.params.push_back(NodeType::Param("sample_spacing", Variant::FLOAT, 2.f));
	t.params.push_back(NodeType::Param("margin", Variant::FLOAT, 4.f));
	t.params.push_back(NodeType::Param("max_box_size", Variant::FLOAT, 128.f));

	t.compile_func = compile_sampled_range_2d;

	t.process_buffer_func = [](Runtime::ProcessBufferContext &ctx) {
		ZN_PROFILE_SCOPE_NAMED("NODE_SAMPLED_RANGE_2D");
		const SampledRange2DProgram &program = *ctx.get_params<SampledRange2DParams>().program;
		const Runtime::Buffer &x = ctx.get_input(0);
		const Runtime::Buffer &z = ctx.get_input(1);
		const Runtime::Buffer &y = ctx.get_input(2);
		Runtime::Buffer &out = ctx.get_output(0);
		const unsigned int count = out.size;
		const float *values[3] = { x.data, z.data, y.data };

		SampledRange2DProgram::Scratch &scratch = SampledRange2DProgram::get_tls_scratch();

		// Bounds of the batch let the inner function skip what cannot contribute. Not worth it for a few values.
		Interval bounds[3];
		bool use_bounds = count >= 16;
		for (unsigned int port = 0; port < 3 && use_bounds; ++port) {
			float lowest = values[port][0];
			float highest = lowest;
			for (unsigned int i = 0; i < count; ++i) {
				const float v = values[port][i];
				use_bounds = use_bounds && std::isfinite(v);
				lowest = v < lowest ? v : lowest;
				highest = v > highest ? v : highest;
			}
			bounds[port] = Interval(lowest, highest);
		}

		program.evaluate(scratch, values, use_bounds ? bounds : nullptr, count, ctx.get_lod(), out.data);
	};

	t.range_analysis_func = [](Runtime::RangeAnalysisContext &ctx) {
		const SampledRange2DProgram &program = *ctx.get_params<SampledRange2DParams>().program;
		const Interval box[3] = { ctx.get_input(0), ctx.get_input(1), ctx.get_input(2) };

		Interval range;
		if (program.try_sample_range(box, ctx.get_lod(), range)) {
			ctx.set_output(0, range);
			return;
		}

		// Ordinary range analysis of the function
		SampledRange2DProgram::Scratch &scratch = SampledRange2DProgram::get_tls_scratch();
		program.runtime.prepare_state(scratch.state, 1, false);
		scratch.state.set_lod(ctx.get_lod());
		Interval inner_box[3];
		program.get_inner_intervals(box, inner_box);
		program.runtime.analyze_range(scratch.state, Span<const Interval>(inner_box, program.input_count));
		ctx.set_output(0, scratch.state.get_range(program.runtime.get_output_info(0).buffer_address));
	};
}

} // namespace zylann::voxel::pg

#endif // VOXEL_GRAPH_NODE_SAMPLED_RANGE_2D_H
