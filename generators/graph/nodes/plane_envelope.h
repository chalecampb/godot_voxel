#ifndef VOXEL_GRAPH_NODES_PLANE_ENVELOPE_H
#define VOXEL_GRAPH_NODES_PLANE_ENVELOPE_H

#include "../../../util/profiling.h"
#include "../node_type_db.h"
#include "../plane_envelope.h"
#include "noise.h"

#include <cstdio>
#include <string>

namespace zylann::voxel::pg {

namespace plane_envelope_detail {

inline std::string glsl_float(float v) {
	char buf[64];
	std::snprintf(buf, sizeof(buf), "(%.8e)", double(v));
	return buf;
}

inline std::string glsl_int(int v) {
	char buf[32];
	std::snprintf(buf, sizeof(buf), "%d", v);
	return buf;
}

// Unrolled GLSL, one statement group per peak in the same order as plane_envelope_2d. Placeholders in order: x, z,
// height, dx, dz.
inline std::string make_plane_envelope_glsl(const PlaneEnvelopeParams &p) {
	const std::vector<float> &v = p.data->values;
	const int32_t stride = plane_envelope_stride(p.planes_per_peak);
	std::string code;
	code += "vec2 vg_p = vec2({}, {});\n";
	code += "float vg_env = " + glsl_float(p.floor) + ";\n";
	code += "vec2 vg_e = vec2(0.0);\n";
	for (int32_t peak = 0; peak < p.peak_count; ++peak) {
		const float *b = v.data() + peak * stride;
		const std::string k = glsl_int(peak);
		code += "{\n";
		code += "float vg_px = vg_p.x - " + glsl_float(b[0]) + ";\n";
		code += "float vg_pz = vg_p.y - " + glsl_float(b[1]) + ";\n";
		const float *pl = b + 2;
		code += "float vg_h" + k + " = " + glsl_float(pl[0]) + " + " + glsl_float(pl[1]) + " * vg_px + " +
				glsl_float(pl[2]) + " * vg_pz;\n";
		code += "vec2 vg_g" + k + " = vec2(" + glsl_float(pl[1]) + ", " + glsl_float(pl[2]) + ");\n";
		code += "float vg_w;\n";
		for (int32_t j = 1; j < p.planes_per_peak; ++j) {
			const float *q = pl + 3 * j;
			code += "vg_w = " + glsl_float(q[0]) + " + " + glsl_float(q[1]) + " * vg_px + " + glsl_float(q[2]) +
					" * vg_pz;\n";
			code += "if (vg_w < vg_h" + k + ") { vg_h" + k + " = vg_w; vg_g" + k + " = vec2(" + glsl_float(q[1]) + ", " +
					glsl_float(q[2]) + "); }\n";
		}
		code += "if (vg_h" + k + " > vg_env) { vg_env = vg_h" + k + "; vg_e = vg_g" + k + "; }\n";
		code += "}\n";
	}
	code += "{} = vg_env;\n";
	code += "{} = vg_e.x;\n";
	code += "{} = vg_e.y;\n";
	return code;
}

} // namespace plane_envelope_detail

void register_plane_envelope_node(Span<NodeType> types) {
	using namespace plane_envelope_detail;
	using namespace math;

	NodeType &t = types[VoxelGraphFunction::NODE_PLANE_ENVELOPE_2D];
	t.name = "PlaneEnvelope2D";
	t.category = CATEGORY_GENERATE;
	t.inputs.push_back(NodeType::Port("x", 0.f, VoxelGraphFunction::AUTO_CONNECT_X));
	t.inputs.push_back(NodeType::Port("z", 0.f, VoxelGraphFunction::AUTO_CONNECT_Z));
	t.outputs.push_back(NodeType::Port("height"));
	t.outputs.push_back(NodeType::Port("dx"));
	t.outputs.push_back(NodeType::Port("dz"));
	t.params.push_back(NodeType::Param("planes_per_peak", Variant::INT, 6));
	t.params.push_back(NodeType::Param("peaks", Variant::PACKED_FLOAT32_ARRAY, PackedFloat32Array()));
	t.params.push_back(NodeType::Param("floor", Variant::FLOAT, 0.f));

	t.compile_func = [](CompileContext &ctx) {
		const int32_t planes = int(ctx.get_param(0));
		const PackedFloat32Array packed = ctx.get_param(1);
		const float floor = ctx.get_param(2);
		std::vector<float> values;
		values.reserve(size_t(packed.size()));
		for (int i = 0; i < packed.size(); ++i) {
			values.push_back(packed[i]);
		}
		if (!is_valid_plane_envelope_input(planes, floor, values)) {
			ctx.make_error(String("PlaneEnvelope2D has invalid parameters"));
			return;
		}
		PlaneEnvelopeData *data = ZN_NEW(PlaneEnvelopeData);
		data->values = std::move(values);
		PlaneEnvelopeParams p;
		p.planes_per_peak = planes;
		p.peak_count = int32_t(data->values.size() / size_t(plane_envelope_stride(planes)));
		p.floor = floor;
		p.data = data;
		ctx.set_params(p);
		ctx.add_delete_cleanup(data);
	};

	t.process_buffer_func = [](Runtime::ProcessBufferContext &ctx) {
		ZN_PROFILE_SCOPE_NAMED("NODE_PLANE_ENVELOPE_2D");
		const Runtime::Buffer &x = ctx.get_input(0);
		const Runtime::Buffer &z = ctx.get_input(1);
		Runtime::Buffer &out_h = ctx.get_output(0);
		Runtime::Buffer &out_dx = ctx.get_output(1);
		Runtime::Buffer &out_dz = ctx.get_output(2);
		const PlaneEnvelopeParams p = ctx.get_params<PlaneEnvelopeParams>();
		for (uint32_t i = 0; i < out_h.size; ++i) {
			plane_envelope_2d(p, x.data[i], z.data[i], out_h.data[i], out_dx.data[i], out_dz.data[i]);
		}
	};

	t.range_analysis_func = [](Runtime::RangeAnalysisContext &ctx) {
		const PlaneEnvelopeParams p = ctx.get_params<PlaneEnvelopeParams>();
		const Interval x = ctx.get_input(0);
		const Interval z = ctx.get_input(1);
		float h_min;
		float h_max;
		float dx_min;
		float dx_max;
		float dz_min;
		float dz_max;
		plane_envelope_range(p, x.min, x.max, z.min, z.max, h_min, h_max, dx_min, dx_max, dz_min, dz_max);
		ctx.set_output(0, Interval(h_min, h_max));
		ctx.set_output(1, Interval(dx_min, dx_max));
		ctx.set_output(2, Interval(dz_min, dz_max));
	};

#ifdef VOXEL_ENABLE_GPU
	t.shader_gen_func = [](ShaderGenContext &ctx) {
		// Params are read from the compiled node, so the generated source contains the same values as the CPU path
		const int32_t planes = int(ctx.get_param(0));
		const PackedFloat32Array packed = ctx.get_param(1);
		const float floor = ctx.get_param(2);
		std::vector<float> values;
		for (int i = 0; i < packed.size(); ++i) {
			values.push_back(packed[i]);
		}
		// Shader generation can run without compilation, so it validates the same way compile does. The GLSL
		// generator indexes the peak data by stride, so invalid input must not reach it.
		if (!is_valid_plane_envelope_input(planes, floor, values)) {
			ctx.make_error(String("PlaneEnvelope2D has invalid parameters"));
			return;
		}
		PlaneEnvelopeData data;
		data.values = std::move(values);
		PlaneEnvelopeParams p;
		p.planes_per_peak = planes;
		p.peak_count = int32_t(data.values.size() / size_t(plane_envelope_stride(planes)));
		p.floor = floor;
		p.data = &data;
		const std::string code = make_plane_envelope_glsl(p);
		ctx.add_format(
				code.c_str(),
				ctx.get_input_name(0),
				ctx.get_input_name(1),
				ctx.get_output_name(0),
				ctx.get_output_name(1),
				ctx.get_output_name(2)
		);
	};
#endif
}

} // namespace zylann::voxel::pg

#endif // VOXEL_GRAPH_NODES_PLANE_ENVELOPE_H
