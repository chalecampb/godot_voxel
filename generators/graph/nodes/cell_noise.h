#ifndef VOXEL_GRAPH_NODES_CELL_NOISE_H
#define VOXEL_GRAPH_NODES_CELL_NOISE_H

#include "../../../util/profiling.h"
#include "../cell_noise_math.h"
#include "../node_type_db.h"
#include "noise.h"

#include <cstdio>
#include <string>

namespace zylann::voxel::pg {

namespace cell_noise_detail {

// Formats a float as a GLSL literal with enough digits to round-trip float32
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

inline void replace_token(std::string &s, const char *token, const std::string &value) {
	const std::string t(token);
	size_t pos = 0;
	while ((pos = s.find(t, pos)) != std::string::npos) {
		s.replace(pos, t.size(), value);
		pos += value.size();
	}
}

// Reads node parameters in declaration order. Works for compile-time and shader-generation contexts.
template <typename TContext>
SlopeCellNoiseParams read_slope_cell_noise_params(const TContext &ctx) {
	SlopeCellNoiseParams p;
	p.octaves = int(ctx.get_param(0));
	p.frequency = ctx.get_param(1);
	p.gain = ctx.get_param(2);
	p.lacunarity = ctx.get_param(3);
	p.offset_x = ctx.get_param(4);
	p.offset_z = ctx.get_param(5);
	p.amplitude = ctx.get_param(6);
	p.direction_exponent = ctx.get_param(7);
	p.direction_floor = ctx.get_param(8);
	p.slope_feedback = ctx.get_param(9);
	p.jitter = ctx.get_param(10);
	p.salt_x = ctx.get_param(11);
	p.salt_y = ctx.get_param(12);
	return p;
}

template <typename TContext>
HashCellularParams read_hash_cellular_params(const TContext &ctx) {
	HashCellularParams p;
	p.jitter = ctx.get_param(0);
	p.margin = ctx.get_param(1);
	p.salt_x = ctx.get_param(2);
	p.salt_y = ctx.get_param(3);
	return p;
}

// GLSL for SlopeCellNoise2D, a translation of slope_cell_noise_2d. Placeholders in order: x, z, slope_x, slope_z,
// strength, out. Constants are substituted by token before the placeholders are filled.
inline std::string make_slope_cell_noise_glsl(const SlopeCellNoiseParams &p) {
	std::string code = R"GLSL({
vec2 vg_p = vec2({}, {});
vec2 vg_s = vec2({}, {});
float vg_amp = $AMPLITUDE$ * {};
float vg_freq = $FREQUENCY$;
float vg_h = 0.0;
for (int vg_oct = 0; vg_oct < $OCTAVES$; ++vg_oct) {
    float vg_k = pow(max(dot(vg_s, vg_s), $DIR_FLOOR$), $DIR_EXPONENT$);
    vec2 vg_dir = vg_s * vg_k;
    vec2 vg_side = vec2(-vg_dir.y, vg_dir.x) * 6.2831853;
    vec2 vg_q = vg_p * vg_freq + vec2($OFFSET_X$, $OFFSET_Z$);
    if (!(abs(vg_q.x) < 1e7 && abs(vg_q.y) < 1e7)) {
        break;
    }
    vec2 vg_c = floor(vg_q);
    vec2 vg_f = vg_q - vg_c;
    float vg_sum = 0.0;
    vec2 vg_g = vec2(0.0);
    float vg_w = 0.0;
    for (int vg_a = -1; vg_a <= 1; ++vg_a) {
        for (int vg_b = -1; vg_b <= 1; ++vg_b) {
            vec2 vg_o = vec2(float(vg_a), float(vg_b));
            vec2 vg_hc = vg_c + vg_o;
            vec2 vg_r = (vg_f - vg_o) - $JITTER$ * vec2(vg_hash_value_noise_lattice(vg_hc), vg_hash_value_noise_lattice(vg_hc + vec2($SALT_X$, $SALT_Y$)));
            float vg_wt = max(0.0, exp(-dot(vg_r, vg_r) * 2.0) - 0.01111);
            float vg_ph = dot(vg_r, vg_side);
            vg_sum += cos(vg_ph) * vg_wt;
            vg_g += -sin(vg_ph) * vg_side * vg_wt;
            vg_w += vg_wt;
        }
    }
    float vg_d = max(vg_w, 0.001);
    vg_h += (vg_sum / vg_d) * vg_amp;
    vg_s += (vg_g / vg_d) * vg_amp * vg_freq * $SLOPE_FEEDBACK$;
    vg_amp *= $GAIN$;
    vg_freq *= $LACUNARITY$;
}
{} = vg_h;
})GLSL";
	replace_token(code, "$AMPLITUDE$", glsl_float(p.amplitude));
	replace_token(code, "$FREQUENCY$", glsl_float(p.frequency));
	replace_token(code, "$OCTAVES$", glsl_int(p.octaves));
	replace_token(code, "$DIR_FLOOR$", glsl_float(p.direction_floor));
	replace_token(code, "$DIR_EXPONENT$", glsl_float(p.direction_exponent));
	replace_token(code, "$OFFSET_X$", glsl_float(p.offset_x));
	replace_token(code, "$OFFSET_Z$", glsl_float(p.offset_z));
	replace_token(code, "$JITTER$", glsl_float(p.jitter));
	replace_token(code, "$SALT_X$", glsl_float(p.salt_x));
	replace_token(code, "$SALT_Y$", glsl_float(p.salt_y));
	replace_token(code, "$SLOPE_FEEDBACK$", glsl_float(p.slope_feedback));
	replace_token(code, "$GAIN$", glsl_float(p.gain));
	replace_token(code, "$LACUNARITY$", glsl_float(p.lacunarity));
	return code;
}

// GLSL for HashCellular2D, a translation of hash_cellular_2d. Placeholders in order: x, y, f1, f2.
inline std::string make_hash_cellular_glsl(const HashCellularParams &p) {
	std::string code = R"GLSL({
vec2 vg_p = vec2({}, {});
vec2 vg_c = floor(vg_p);
vec2 vg_f = vg_p - vg_c;
float vg_f1 = 10.0;
float vg_f2 = 10.0;
if (abs(vg_p.x) < 1e7 && abs(vg_p.y) < 1e7) {
    for (int vg_a = -1; vg_a <= 1; ++vg_a) {
        for (int vg_b = -1; vg_b <= 1; ++vg_b) {
            vec2 vg_o = vec2(float(vg_a), float(vg_b));
            vec2 vg_hc = vg_c + vg_o;
            vec2 vg_d = (vg_o + vec2($MARGIN$)) + $JITTER$ * vec2(vg_hash_value_noise_lattice(vg_hc), vg_hash_value_noise_lattice(vg_hc + vec2($SALT_X$, $SALT_Y$))) - vg_f;
            float vg_v = dot(vg_d, vg_d);
            if (vg_v < vg_f1) {
                vg_f2 = vg_f1;
                vg_f1 = vg_v;
            } else if (vg_v < vg_f2) {
                vg_f2 = vg_v;
            }
        }
    }
} else {
    vg_f1 = 0.0;
    vg_f2 = 0.0;
}
{} = vg_f1;
{} = vg_f2;
})GLSL";
	replace_token(code, "$MARGIN$", glsl_float(p.margin));
	replace_token(code, "$JITTER$", glsl_float(p.jitter));
	replace_token(code, "$SALT_X$", glsl_float(p.salt_x));
	replace_token(code, "$SALT_Y$", glsl_float(p.salt_y));
	return code;
}

} // namespace cell_noise_detail

void register_cell_noise_nodes(Span<NodeType> types) {
	using namespace cell_noise_detail;
	using namespace math;

	{
		// Slope-driven cell noise (see cell_noise_math.h), requirement WRLD-36
		NodeType &t = types[VoxelGraphFunction::NODE_SLOPE_CELL_NOISE_2D];
		t.name = "SlopeCellNoise2D";
		t.category = CATEGORY_GENERATE;
		t.inputs.push_back(NodeType::Port("x", 0.f, VoxelGraphFunction::AUTO_CONNECT_X));
		t.inputs.push_back(NodeType::Port("z", 0.f, VoxelGraphFunction::AUTO_CONNECT_Z));
		t.inputs.push_back(NodeType::Port("slope_x", 0.f));
		t.inputs.push_back(NodeType::Port("slope_z", 0.f));
		t.inputs.push_back(NodeType::Port("strength", 1.f));
		t.outputs.push_back(NodeType::Port("out"));
		t.params.push_back(NodeType::Param("octaves", Variant::INT, 4));
		t.params.push_back(NodeType::Param("frequency", Variant::FLOAT, 1.f));
		t.params.push_back(NodeType::Param("gain", Variant::FLOAT, 0.5f));
		t.params.push_back(NodeType::Param("lacunarity", Variant::FLOAT, 2.f));
		t.params.push_back(NodeType::Param("offset_x", Variant::FLOAT, 0.f));
		t.params.push_back(NodeType::Param("offset_z", Variant::FLOAT, 0.f));
		t.params.push_back(NodeType::Param("amplitude", Variant::FLOAT, 1.f));
		t.params.push_back(NodeType::Param("direction_exponent", Variant::FLOAT, 0.f));
		t.params.push_back(NodeType::Param("direction_floor", Variant::FLOAT, 0.04f));
		t.params.push_back(NodeType::Param("slope_feedback", Variant::FLOAT, 0.f));
		t.params.push_back(NodeType::Param("jitter", Variant::FLOAT, 0.8f));
		t.params.push_back(NodeType::Param("salt_x", Variant::FLOAT, 17.2f));
		t.params.push_back(NodeType::Param("salt_y", Variant::FLOAT, 9.1f));

		t.compile_func = [](CompileContext &ctx) {
			const SlopeCellNoiseParams p = read_slope_cell_noise_params(ctx);
			if (!is_valid_slope_cell_noise_params(p)) {
				ctx.make_error(String("SlopeCellNoise2D has invalid parameters"));
				return;
			}
			ctx.set_params(p);
		};

		t.process_buffer_func = [](Runtime::ProcessBufferContext &ctx) {
			ZN_PROFILE_SCOPE_NAMED("NODE_SLOPE_CELL_NOISE_2D");
			const Runtime::Buffer &x = ctx.get_input(0);
			const Runtime::Buffer &z = ctx.get_input(1);
			const Runtime::Buffer &slope_x = ctx.get_input(2);
			const Runtime::Buffer &slope_z = ctx.get_input(3);
			const Runtime::Buffer &strength = ctx.get_input(4);
			Runtime::Buffer &out = ctx.get_output(0);
			const SlopeCellNoiseParams p = ctx.get_params<SlopeCellNoiseParams>();
			for (uint32_t i = 0; i < out.size; ++i) {
				out.data[i] = slope_cell_noise_2d(
						p, x.data[i], z.data[i], slope_x.data[i], slope_z.data[i], strength.data[i]
				);
			}
		};

		t.range_analysis_func = [](Runtime::RangeAnalysisContext &ctx) {
			const SlopeCellNoiseParams p = ctx.get_params<SlopeCellNoiseParams>();
			const Interval strength = ctx.get_input(4);
			float lo;
			float hi;
			slope_cell_noise_range(p, strength.min, strength.max, lo, hi);
			ctx.set_output(0, Interval(lo, hi));
		};

#ifdef VOXEL_ENABLE_GPU
		t.shader_gen_func = [](ShaderGenContext &ctx) {
			ctx.require_lib_code("vg_hash_value_noise", g_hash_value_noise_glsl);
			const SlopeCellNoiseParams p = read_slope_cell_noise_params(ctx);
			const std::string code = make_slope_cell_noise_glsl(p);
			ctx.add_format(
					code.c_str(),
					ctx.get_input_name(0),
					ctx.get_input_name(1),
					ctx.get_input_name(2),
					ctx.get_input_name(3),
					ctx.get_input_name(4),
					ctx.get_output_name(0)
			);
		};
#endif
	}

	{
		// Nearest and second nearest squared distances to jittered points (see cell_noise_math.h), WRLD-36
		NodeType &t = types[VoxelGraphFunction::NODE_HASH_CELLULAR_2D];
		t.name = "HashCellular2D";
		t.category = CATEGORY_GENERATE;
		t.inputs.push_back(NodeType::Port("x", 0.f, VoxelGraphFunction::AUTO_CONNECT_X));
		t.inputs.push_back(NodeType::Port("y", 0.f, VoxelGraphFunction::AUTO_CONNECT_Z));
		t.outputs.push_back(NodeType::Port("f1"));
		t.outputs.push_back(NodeType::Port("f2"));
		t.params.push_back(NodeType::Param("jitter", Variant::FLOAT, 0.7f));
		t.params.push_back(NodeType::Param("margin", Variant::FLOAT, 0.15f));
		t.params.push_back(NodeType::Param("salt_x", Variant::FLOAT, 19.2f));
		t.params.push_back(NodeType::Param("salt_y", Variant::FLOAT, 7.3f));

		t.compile_func = [](CompileContext &ctx) {
			const HashCellularParams p = read_hash_cellular_params(ctx);
			if (!is_valid_hash_cellular_params(p)) {
				ctx.make_error(String("HashCellular2D has invalid parameters"));
				return;
			}
			ctx.set_params(p);
		};

		t.process_buffer_func = [](Runtime::ProcessBufferContext &ctx) {
			ZN_PROFILE_SCOPE_NAMED("NODE_HASH_CELLULAR_2D");
			const Runtime::Buffer &x = ctx.get_input(0);
			const Runtime::Buffer &y = ctx.get_input(1);
			Runtime::Buffer &out_f1 = ctx.get_output(0);
			Runtime::Buffer &out_f2 = ctx.get_output(1);
			const HashCellularParams p = ctx.get_params<HashCellularParams>();
			for (uint32_t i = 0; i < out_f1.size; ++i) {
				hash_cellular_2d(p, x.data[i], y.data[i], out_f1.data[i], out_f2.data[i]);
			}
		};

		t.range_analysis_func = [](Runtime::RangeAnalysisContext &ctx) {
			const HashCellularParams p = ctx.get_params<HashCellularParams>();
			ctx.set_output(0, Interval(0.f, hash_cellular_output_max(p, false)));
			ctx.set_output(1, Interval(0.f, hash_cellular_output_max(p, true)));
		};

#ifdef VOXEL_ENABLE_GPU
		t.shader_gen_func = [](ShaderGenContext &ctx) {
			ctx.require_lib_code("vg_hash_value_noise", g_hash_value_noise_glsl);
			const HashCellularParams p = read_hash_cellular_params(ctx);
			const std::string code = make_hash_cellular_glsl(p);
			ctx.add_format(
					code.c_str(),
					ctx.get_input_name(0),
					ctx.get_input_name(1),
					ctx.get_output_name(0),
					ctx.get_output_name(1)
			);
		};
#endif
	}
}

} // namespace zylann::voxel::pg

#endif // VOXEL_GRAPH_NODES_CELL_NOISE_H
