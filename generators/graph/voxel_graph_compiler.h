#ifndef VOXEL_GRAPH_COMPILER_H
#define VOXEL_GRAPH_COMPILER_H

#include "../../util/containers/std_vector.h"
#include "voxel_graph_function.h"
#include "voxel_graph_runtime.h"
#include <type_traits>

namespace zylann::voxel::pg {

struct PortRemap {
	ProgramGraph::PortLocation original;
	// Can have null ID, means the port expanded into nothing.
	ProgramGraph::PortLocation expanded;
};

struct ExpandedNodeRemap {
	uint32_t expanded_node_id;
	uint32_t original_node_id;
};

struct GraphRemappingInfo {
	// Used for debug output previews in the editor
	StdVector<PortRemap> user_to_expanded_ports;
	// Used for error reporting
	StdVector<ExpandedNodeRemap> expanded_to_user_node_ids;
};

// Expanded `function` must have exactly these inputs, in this order, and one output.
inline bool has_cached_2d_signature(const VoxelGraphFunction &func) {
	Span<const VoxelGraphFunction::Port> input_defs = func.get_input_definitions();
	Span<const VoxelGraphFunction::Port> output_defs = func.get_output_definitions();
	return input_defs.size() == 2 && input_defs[0].type == VoxelGraphFunction::NODE_INPUT_X &&
			input_defs[1].type == VoxelGraphFunction::NODE_INPUT_Z && output_defs.size() == 1;
}

// Node port feeding a SampledRange2D function input of this type: x, z or y. -1 if the type is not allowed.
inline int get_sampled_range_2d_port(VoxelGraphFunction::NodeTypeID input_type) {
	switch (input_type) {
		case VoxelGraphFunction::NODE_INPUT_X:
			return 0;
		case VoxelGraphFunction::NODE_INPUT_Z:
			return 1;
		case VoxelGraphFunction::NODE_INPUT_Y:
			return 2;
		default:
			return -1;
	}
}

// Returns a description of what is wrong with a SampledRange2D node's parameters, or null.
inline const char *validate_sampled_range_2d(
		const Ref<VoxelGraphFunction> &func,
		float sample_spacing,
		float margin,
		float max_box_size
) {
	if (func.is_null()) {
		return "function is null";
	}
	if (!(sample_spacing >= 0.25f && sample_spacing <= 1024.f)) {
		return "sample_spacing must be between 0.25 and 1024";
	}
	if (!(margin >= 0.f && margin <= 1e6f)) {
		return "margin must be zero or positive";
	}
	if (!(max_box_size >= 0.f && max_box_size <= sample_spacing * 512.f)) {
		return "max_box_size must be between 0 and 512 times sample_spacing";
	}
	const Span<const VoxelGraphFunction::Port> inputs = func->get_input_definitions();
	unsigned int port_mask = 0;
	for (unsigned int i = 0; i < inputs.size(); ++i) {
		const int port = get_sampled_range_2d_port(inputs[i].type);
		if (port < 0 || (port_mask & (1 << port)) != 0) {
			port_mask = 0;
			break;
		}
		port_mask |= 1 << port;
	}
	if ((port_mask != 0b011 && port_mask != 0b111) || func->get_output_definitions().size() != 1) {
		return "the function must have inputs InputX, InputZ, optionally InputY, and exactly one output";
	}
	return nullptr;
}

// The pieces of the equivalence merge pass of `expand_graph`, declared here for tests.
struct NodePair {
	uint32_t node1_id; // On node1's branch
	uint32_t node2_id; // On node2's branch

	inline bool operator==(const NodePair &other) const {
		return node1_id == other.node1_id && node2_id == other.node2_id;
	}

	inline bool operator!=(const NodePair &other) const {
		return node1_id != other.node1_id || node2_id != other.node2_id;
	}
};

bool is_node_equivalent(
		const ProgramGraph &graph,
		const ProgramGraph::Node &node1,
		const ProgramGraph::Node &node2,
		StdVector<NodePair> &equivalences
);
// Removes node 2 and moves its output connections to node 1. The two nodes must have the same type.
void merge_node(ProgramGraph &graph, uint32_t node1_id, uint32_t node2_id, GraphRemappingInfo *remap_info);
void merge_equivalences(ProgramGraph &graph, GraphRemappingInfo *remap_info);

// Pre-processes the graph and applies some optimizations before doing the main compilation pass.
// This can involve some nodes getting removed or replaced with new ones.
// If `expand_cached_2d` is true, Cached2D and SampledRange2D nodes are inlined as exact copies of their function
// (used for shaders).
CompilationResult expand_graph(
		const ProgramGraph &graph,
		ProgramGraph &expanded_graph,
		Span<const VoxelGraphFunction::Port> input_defs,
		StdVector<uint32_t> *input_node_ids,
		const NodeTypeDB &type_db,
		GraphRemappingInfo *remap_info,
		const bool debug,
		const bool expand_cached_2d = false
);

// Checks the expanded graph of a SampledRange2D function. Returns a description of what is wrong, or null.
const char *validate_sampled_range_2d_contents(
		const VoxelGraphFunction &func,
		const ProgramGraph &expanded,
		const NodeTypeDB &type_db
);

// Functions usable by node implementations during the compilation stage
class CompileContext {
public:
	CompileContext(
			/*const ProgramGraph::Node &node,*/ StdVector<uint16_t> &program,
			StdVector<Runtime::HeapResource> &heap_resources,
			Span<const Variant> params
	) :
			/*_node(node),*/ _program(program), _heap_resources(heap_resources), _params(params) {}

	const Variant &get_param(size_t i) const {
		ZN_ASSERT(i < _params.size());
		return _params[i];
	}

	// Stores compile-time parameters the node will need. T must be a POD struct.
	template <typename T>
	void set_params(T params) {
		static_assert(std::is_standard_layout_v<T> == true);
		static_assert(std::is_trivial_v<T> == true);

		// Can be called only once per node
		CRASH_COND(_params_added);
		// We will need to align memory, so the struct will not be immediately stored here.
		// Instead we put a header that tells how much to advance in order to reach the beginning of the struct,
		// which will be at an aligned position.
		// We align to the maximum alignment between the struct,
		// and the type of word we store inside the program buffer, which is uint16.
		const size_t params_alignment = math::max(alignof(T), alignof(uint16_t));
		const size_t params_offset_index = _program.size();
		// Prepare space to store the offset (at least 1 since that header is one word)
		_program.push_back(1);
		// Align memory for the struct.
		// Note, we index with words, not bytes.
		const size_t struct_offset =
				math::alignup(_program.size() * sizeof(uint16_t), params_alignment) / sizeof(uint16_t);
		if (struct_offset > _program.size()) {
			_program.resize(struct_offset);
		}
		// Write offset in header
		_program[params_offset_index] = struct_offset - params_offset_index;
		// Allocate space for the struct. It is measured in words, so it can be up to 1 byte larger.
		_params_size_in_words = (sizeof(T) + sizeof(uint16_t) - 1) / sizeof(uint16_t);
		_program.resize(_program.size() + _params_size_in_words);
		// Write struct
		T &p = *reinterpret_cast<T *>(&_program[struct_offset]);
		p = params;

		_params_added = true;
	}

	// In case the compilation step produces a resource to be deleted
	template <typename T>
	void add_delete_cleanup(T *ptr) {
		static_assert(!std::is_base_of<Object, T>::value);
		Runtime::HeapResource hr;
		hr.ptr = ptr;
		hr.deleter = [](void *p) {
			T *tp = reinterpret_cast<T *>(p);
			ZN_DELETE(tp);
		};
		_heap_resources.push_back(hr);
	}

	void make_error(String message) {
		_error_message = message;
		_has_error = true;
	}

	bool has_error() const {
		return _has_error;
	}

	const String &get_error_message() const {
		return _error_message;
	}

	size_t get_params_size_in_words() const {
		return _params_size_in_words;
	}

private:
	// const ProgramGraph::Node &_node;
	StdVector<uint16_t> &_program;
	StdVector<Runtime::HeapResource> &_heap_resources;
	Span<const Variant> _params;
	String _error_message;
	size_t _params_size_in_words = 0;
	bool _has_error = false;
	bool _params_added = false;
};

typedef void (*CompileFunc)(CompileContext &);

} // namespace zylann::voxel::pg

#endif // VOXEL_GRAPH_COMPILER_H
