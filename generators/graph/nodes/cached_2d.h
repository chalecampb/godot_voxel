#include "../../../util/profiling.h"
#include "../cached_2d_field.h"
#include "../node_type_db.h"
#include "../voxel_graph_compiler.h"
#include <cmath>

namespace zylann::voxel::pg {

// Compiled data of one Cached2D node: the inner function and the cache of its values.
struct Cached2DProgram {
	Cached2DField field;
	Runtime runtime;

	Cached2DProgram(float spacing, unsigned int max_tiles) : field(spacing, max_tiles) {}
};

// Runs the inner function at the given positions. Thread-safe, each thread keeps its own runtime state.
struct Cached2DEvaluator {
	const Runtime &runtime;

	void operator()(Span<const float> x, Span<const float> z, Span<float> out) const {
		static thread_local Runtime::State state;
		const unsigned int count = static_cast<unsigned int>(x.size());
		runtime.prepare_state(state, count, false);
		const Span<const float> inputs[2] = { x, z };
		runtime.generate_set(state, Span<const Span<const float>>(inputs, 2), false, nullptr);
		const Runtime::Buffer &result = state.get_buffer(runtime.get_output_info(0).buffer_address);
		for (size_t i = 0; i < out.size(); ++i) {
			out[i] = result.data[i];
		}
	}
};

struct Cached2DParams {
	Cached2DProgram *program;
};

// Expanded `function` must have exactly these inputs, in this order, and one output.
inline bool has_cached_2d_signature(const VoxelGraphFunction &func) {
	Span<const VoxelGraphFunction::Port> input_defs = func.get_input_definitions();
	Span<const VoxelGraphFunction::Port> output_defs = func.get_output_definitions();
	return input_defs.size() == 2 && input_defs[0].type == VoxelGraphFunction::NODE_INPUT_X &&
			input_defs[1].type == VoxelGraphFunction::NODE_INPUT_Z && output_defs.size() == 1;
}

void compile_cached_2d(CompileContext &ctx) {
	Ref<VoxelGraphFunction> func = ctx.get_param(0);
	const float spacing = ctx.get_param(1).operator float();
	const int64_t max_tiles = ctx.get_param(2).operator int64_t();

	if (func.is_null()) {
		ctx.make_error("Cached2D: function is null");
		return;
	}
	if (!std::isfinite(spacing) || !(spacing > 0.f)) {
		ctx.make_error("Cached2D: spacing must be a finite number above 0");
		return;
	}
	if (max_tiles < 16) {
		ctx.make_error("Cached2D: max_tiles must be at least 16");
		return;
	}
	if (!has_cached_2d_signature(**func)) {
		ctx.make_error("Cached2D: the function must have inputs [InputX, InputZ] and exactly one output");
		return;
	}

	const NodeTypeDB &type_db = NodeTypeDB::get_singleton();
	const Span<const VoxelGraphFunction::Port> input_defs = func->get_input_definitions();

	ProgramGraph expanded;
	const CompilationResult expand_result =
			expand_graph(func->get_graph(), expanded, input_defs, nullptr, type_db, nullptr, false);
	if (!expand_result.success) {
		ctx.make_error(String("Cached2D subgraph: {0} (inner node {1})")
							   .format(varray(expand_result.message, expand_result.node_id)));
		return;
	}

	if (expanded.find_node([](const ProgramGraph::Node &node) {
			return node.type_id == VoxelGraphFunction::NODE_CACHED_2D;
		}) != ProgramGraph::NULL_ID) {
		ctx.make_error("Cached2D: nested Cached2D is not supported");
		return;
	}

	if (expanded.find_node([&type_db](const ProgramGraph::Node &node) {
			if (type_db.get_type(node.type_id).category != CATEGORY_INPUT) {
				return false;
			}
			return node.type_id != VoxelGraphFunction::NODE_INPUT_X && node.type_id != VoxelGraphFunction::NODE_INPUT_Z;
		}) != ProgramGraph::NULL_ID) {
		ctx.make_error("Cached2D: only InputX and InputZ may be used inside the function");
		return;
	}

	Cached2DProgram *program = ZN_NEW(Cached2DProgram(spacing, static_cast<unsigned int>(max_tiles)));
	const CompilationResult compile_result = program->runtime.compile(**func, false);
	if (!compile_result.success) {
		ZN_DELETE(program);
		ctx.make_error(String("Cached2D subgraph: {0} (inner node {1})")
							   .format(varray(compile_result.message, compile_result.node_id)));
		return;
	}
	if (program->runtime.get_input_count() != 2 || program->runtime.get_output_count() != 1) {
		ZN_DELETE(program);
		ctx.make_error("Cached2D: the function must compile to exactly 2 inputs and 1 output");
		return;
	}

	ctx.add_delete_cleanup(program);
	ctx.set_params(Cached2DParams{ program });
}

void register_cached_2d_nodes(Span<NodeType> types) {
	using namespace math;

	NodeType &t = types[VoxelGraphFunction::NODE_CACHED_2D];
	t.name = "Cached2D";
	t.category = CATEGORY_GENERATE;
	t.inputs.push_back(NodeType::Port("x", 0.f, VoxelGraphFunction::AUTO_CONNECT_X));
	t.inputs.push_back(NodeType::Port("z", 0.f, VoxelGraphFunction::AUTO_CONNECT_Z));
	t.outputs.push_back(NodeType::Port("out"));

	NodeType::Param func_param("function", VoxelGraphFunction::get_class_static(), nullptr);
	t.params.push_back(func_param);
	t.params.push_back(NodeType::Param("spacing", Variant::FLOAT, 0.5f));
	t.params.push_back(NodeType::Param("max_tiles", Variant::INT, 65536));

	t.compile_func = compile_cached_2d;

	t.process_buffer_func = [](Runtime::ProcessBufferContext &ctx) {
		ZN_PROFILE_SCOPE_NAMED("NODE_CACHED_2D");
		const Cached2DParams &params = ctx.get_params<Cached2DParams>();
		const Runtime::Buffer &x = ctx.get_input(0);
		const Runtime::Buffer &z = ctx.get_input(1);
		Runtime::Buffer &out = ctx.get_output(0);
		Cached2DProgram &program = *params.program;
		program.field.sample(
				Span<const float>(x.data, out.size),
				Span<const float>(z.data, out.size),
				Span<float>(out.data, out.size),
				Cached2DEvaluator{ program.runtime }
		);
	};

	t.range_analysis_func = [](Runtime::RangeAnalysisContext &ctx) {
		const Cached2DParams &params = ctx.get_params<Cached2DParams>();
		Cached2DProgram &program = *params.program;
		const Interval x = ctx.get_input(0);
		const Interval z = ctx.get_input(1);

		Interval node_range;
		if (program.field.try_get_node_range(x, z, node_range, Cached2DEvaluator{ program.runtime })) {
			ctx.set_output(0, node_range);
			return;
		}

		// Too many nodes for the cache: analyse the inner function over the nodes covering the box
		static thread_local Runtime::State state;
		program.runtime.prepare_state(state, 1, false);
		const Interval inputs[2] = { program.field.expand_to_nodes(x), program.field.expand_to_nodes(z) };
		program.runtime.analyze_range(state, Span<const Interval>(inputs, 2));
		ctx.set_output(0, state.get_range(program.runtime.get_output_info(0).buffer_address));
	};
}

} // namespace zylann::voxel::pg
