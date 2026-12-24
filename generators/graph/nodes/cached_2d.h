#include "../../../util/godot/core/string.h"
#include "../../../util/profiling.h"
#include "../cached_2d_cache.h"
#include "../node_type_db.h"
#include "../voxel_graph_compiler.h"
#include <cmath>

namespace zylann::voxel::pg {

// Runs the inner function at the given positions. Thread-safe, each thread keeps its own runtime state.
class Cached2DEvaluator : public Cached2DCache::Evaluator {
public:
	explicit Cached2DEvaluator(const Runtime &runtime) : _runtime(runtime) {}

	void evaluate(Span<const float> x, Span<const float> z, Span<float> out) const override {
		static thread_local Runtime::State state;
		const unsigned int count = static_cast<unsigned int>(x.size());
		_runtime.prepare_state(state, count, false);
		const Span<const float> inputs[2] = { x, z };
		_runtime.generate_set(state, Span<const Span<const float>>(inputs, 2), false, nullptr);
		const Runtime::Buffer &result = state.get_buffer(_runtime.get_output_info(0).buffer_address);
		for (size_t i = 0; i < out.size(); ++i) {
			out[i] = result.data[i];
		}
	}

private:
	const Runtime &_runtime;
};

// Compiled data of one Cached2D node: the inner function and the cache of its values.
struct Cached2DProgram {
	Runtime runtime;
	Cached2DEvaluator evaluator;
	Cached2DCache cache;
	unsigned int max_cached_lod;

	Cached2DProgram(const Cached2DCache::Params &params, unsigned int p_max_cached_lod) :
			evaluator(runtime), cache(evaluator, params), max_cached_lod(p_max_cached_lod) {}
};

struct Cached2DParams {
	Cached2DProgram *program;
};

void compile_cached_2d(CompileContext &ctx) {
	Ref<VoxelGraphFunction> func = ctx.get_param(0);
	const float tolerance = ctx.get_param(1).operator float();
	const int64_t max_level = ctx.get_param(2).operator int64_t();
	const int64_t max_memory_mib = ctx.get_param(3).operator int64_t();
	const int64_t max_cached_lod = ctx.get_param(4).operator int64_t();

	if (func.is_null()) {
		ctx.make_error("Cached2D: function is null");
		return;
	}
	{
		const StdString problem = Cached2DCache::validate_params(tolerance, max_level, max_memory_mib, max_cached_lod);
		if (!problem.empty()) {
			ctx.make_error(String("Cached2D: ") + godot::to_godot(std::string_view(problem)));
			return;
		}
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

	Cached2DCache::Params cache_params;
	cache_params.tolerance = tolerance;
	cache_params.max_level = static_cast<int>(max_level);
	cache_params.max_bytes = static_cast<size_t>(max_memory_mib) * 1024 * 1024;
	Cached2DProgram *program = ZN_NEW(Cached2DProgram(cache_params, static_cast<unsigned int>(max_cached_lod)));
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
	t.params.push_back(NodeType::Param("tolerance", Variant::FLOAT, 0.07f));
	t.params.push_back(NodeType::Param("max_level", Variant::INT, 4));
	t.params.push_back(NodeType::Param("max_memory_mib", Variant::INT, 256));
	t.params.push_back(NodeType::Param("max_cached_lod", Variant::INT, 1));

	t.compile_func = compile_cached_2d;

	t.process_buffer_func = [](Runtime::ProcessBufferContext &ctx) {
		ZN_PROFILE_SCOPE_NAMED("NODE_CACHED_2D");
		const Cached2DParams &params = ctx.get_params<Cached2DParams>();
		const Runtime::Buffer &x = ctx.get_input(0);
		const Runtime::Buffer &z = ctx.get_input(1);
		Runtime::Buffer &out = ctx.get_output(0);
		Cached2DProgram &program = *params.program;
		const Span<const float> xs(x.data, out.size);
		const Span<const float> zs(z.data, out.size);
		const Span<float> outs(out.data, out.size);
		if (ctx.get_lod() > program.max_cached_lod) {
			// Coarse levels of detail are computed from the exact function
			program.evaluator.evaluate(xs, zs, outs);
		} else {
			program.cache.sample(xs, zs, outs);
		}
	};

	t.range_analysis_func = [](Runtime::RangeAnalysisContext &ctx) {
		const Cached2DParams &params = ctx.get_params<Cached2DParams>();
		Cached2DProgram &program = *params.program;
		const Interval x = ctx.get_input(0);
		const Interval z = ctx.get_input(1);

		const bool cached = ctx.get_lod() <= program.max_cached_lod;
		Interval node_range;
		if (cached && program.cache.try_get_range(x, z, node_range)) {
			ctx.set_output(0, node_range);
			return;
		}

		// Analyse the inner function. Cached values are interpolated between nodes at most 1 m apart, so the box is
		// widened by that much when they are the ones being returned.
		const real_t margin = cached ? 1.0 : 0.0;
		static thread_local Runtime::State state;
		program.runtime.prepare_state(state, 1, false);
		const Interval inputs[2] = { Interval(x.min - margin, x.max + margin),
									 Interval(z.min - margin, z.max + margin) };
		program.runtime.analyze_range(state, Span<const Interval>(inputs, 2));
		ctx.set_output(0, state.get_range(program.runtime.get_output_info(0).buffer_address));
	};
}

} // namespace zylann::voxel::pg
