#ifndef VOXEL_GRAPH_NODES_ERODED_TERRAIN_HEIGHT_H
#define VOXEL_GRAPH_NODES_ERODED_TERRAIN_HEIGHT_H

// Native CPU port of content/world/eroded_terrain_height_script_node.gd (ErodedTerrainHeightScriptNode).
//
// The GDScript node is the reference. Arithmetic mirrors GDScript evaluation so results are bit-identical
// after the final float32 output conversion:
// - Scalar GDScript values are doubles. They are computed in `double` here.
// - GDScript Vector2/Vector3 are `real_t` (float32) and their operators run in float32. They are computed with
//   `Vector2f`/`Vector3f` here.
// - Where GDScript narrows a double into a vector constructor or a vector-scalar operator, the value is narrowed
//   to float here at the same point.
// - Component reads (`v.x`) are widened to double before scalar arithmetic.
//
// The GPU path emits the GLSL port from eroded_terrain_height_glsl.h, which mirrors
// content/world/eroded_terrain_height.gdshaderinc.

#include "../../../util/math/interval.h"
#include "../../../util/math/vector2f.h"
#include "../../../util/math/vector3f.h"
#include "../node_type_db.h"
#include "../voxel_graph_runtime.h"
#include "eroded_terrain_height_glsl.h"

#include <cmath>
#include <cstdio>
#include <string>

namespace zylann::voxel::pg {

namespace eroded_terrain_height {

// Parameter indices, in the order of the node's parameter list.
enum ParamIndex {
	PARAM_HEIGHT_TILES = 0,
	PARAM_HEIGHT_OCTAVES,
	PARAM_HEIGHT_AMP,
	PARAM_HEIGHT_GAIN,
	PARAM_HEIGHT_LACUNARITY,
	PARAM_EROSION_SCALE,
	PARAM_EROSION_STRENGTH,
	PARAM_EROSION_SLOPE_POWER,
	PARAM_EROSION_CELL_SCALE,
	PARAM_EROSION_HEIGHT_OFFSET,
	PARAM_EROSION_OCTAVES,
	PARAM_EROSION_GAIN,
	PARAM_EROSION_LACUNARITY,
	PARAM_WATER_HEIGHT,
	PARAM_COORDINATE_SCALE,
	PARAM_OUTPUT_HEIGHT_CENTER,
	PARAM_COUNT
};

// Compile-time parameters. Float parameters are doubles, exactly like the GDScript exports.
struct Params {
	double height_tiles;
	int32_t height_octaves;
	double height_amp;
	double height_gain;
	double height_lacunarity;

	double erosion_scale;
	double erosion_strength;
	double erosion_slope_power;
	double erosion_cell_scale;
	double erosion_height_offset;
	int32_t erosion_octaves;
	double erosion_gain;
	double erosion_lacunarity;

	double water_height;
	double coordinate_scale;
	double output_height_center;
};

// GDScript `TAU` (Math_TAU).
constexpr double TAU = 6.28318530717958647692;

// Same comparisons as GDScript's maxf/clampf (core/variant/variant_utility.cpp MAX and CLAMP macros).
inline double maxf_gd(const double a, const double b) {
	return a > b ? a : b;
}

inline double clampf_gd(const double value, const double min_value, const double max_value) {
	return value < min_value ? min_value : (value > max_value ? max_value : value);
}

// Same operation order as zylann::math::dot for Vector2T: a.x * b.x + a.y * b.y in float.
inline float dot2(const Vector2f a, const Vector2f b) {
	return a.x * b.x + a.y * b.y;
}

inline double fract(double value) {
	return value - Math::floor(value);
}

inline double smoothstep(double edge_0, double edge_1, double value) {
	const double t = clampf_gd((value - edge_0) / (edge_1 - edge_0), 0.0, 1.0);
	return t * t * (3.0 - 2.0 * t);
}

inline int clamp_octaves(int octaves) {
	return octaves < 0 ? 0 : (octaves > 12 ? 12 : octaves);
}

// GDScript: `_hash2(value: Vector2) -> Vector2`.
inline Vector2f hash2(const Vector2f value) {
	const Vector2f constants(static_cast<float>(0.3183099), static_cast<float>(0.3678794));
	const Vector2f mixed = value * constants + Vector2f(constants.y, constants.x);
	const double mixed_x = mixed.x;
	const double mixed_y = mixed.y;
	const double hash_value = fract(mixed_x * mixed_y * (mixed_x + mixed_y));
	return Vector2f(
			static_cast<float>(-1.0 + 2.0 * fract(16.0 * static_cast<double>(constants.x) * hash_value)),
			static_cast<float>(-1.0 + 2.0 * fract(16.0 * static_cast<double>(constants.y) * hash_value))
	);
}

// GDScript: `_noised(point: Vector2) -> Vector3`.
inline Vector3f noised(const Vector2f point) {
	const Vector2f integer_point(static_cast<float>(Math::floor(point.x)), static_cast<float>(Math::floor(point.y)));
	const Vector2f fractional_point(static_cast<float>(fract(point.x)), static_cast<float>(fract(point.y)));
	const Vector2f interpolation = fractional_point * fractional_point * fractional_point *
			(fractional_point * (fractional_point * 6.0f - Vector2f(15.0f, 15.0f)) + Vector2f(10.0f, 10.0f));
	const Vector2f derivative = fractional_point * 30.0f * fractional_point *
			(fractional_point * (fractional_point - Vector2f(2.0f, 2.0f)) + Vector2f(1.0f, 1.0f));

	const Vector2f gradient_a = hash2(integer_point);
	const Vector2f gradient_b = hash2(integer_point + Vector2f(1.0f, 0.0f));
	const Vector2f gradient_c = hash2(integer_point + Vector2f(0.0f, 1.0f));
	const Vector2f gradient_d = hash2(integer_point + Vector2f(1.0f, 1.0f));

	const double value_a = dot2(gradient_a, fractional_point);
	const double value_b = dot2(gradient_b, fractional_point - Vector2f(1.0f, 0.0f));
	const double value_c = dot2(gradient_c, fractional_point - Vector2f(0.0f, 1.0f));
	const double value_d = dot2(gradient_d, fractional_point - Vector2f(1.0f, 1.0f));
	const double corner_delta = value_a - value_b - value_c + value_d;

	const double ix = interpolation.x;
	const double iy = interpolation.y;
	const double dx = derivative.x;
	const double dy = derivative.y;
	const double ga_x = gradient_a.x;
	const double ga_y = gradient_a.y;
	const double gb_x = gradient_b.x;
	const double gb_y = gradient_b.y;
	const double gc_x = gradient_c.x;
	const double gc_y = gradient_c.y;
	const double gd_x = gradient_d.x;
	const double gd_y = gradient_d.y;

	return Vector3f(
			static_cast<float>(value_a + ix * (value_b - value_a) + iy * (value_c - value_a) + ix * iy * corner_delta),
			static_cast<float>(
					ga_x + ix * (gb_x - ga_x) + iy * (gc_x - ga_x) + (ix * iy * (ga_x - gb_x - gc_x + gd_x)) +
					dx * (iy * corner_delta + value_b - value_a)
			),
			static_cast<float>(
					ga_y + ix * (gb_y - ga_y) + iy * (gc_y - ga_y) + (ix * iy * (ga_y - gb_y - gc_y + gd_y)) +
					dy * (ix * corner_delta + value_c - value_a)
			)
	);
}

// GDScript: `_fractal_noise(point, frequency, octaves, lacunarity, gain) -> Vector3`.
inline Vector3f fractal_noise(
		const Vector2f point, const double frequency, const int octaves, const double lacunarity, const double gain
) {
	Vector3f noise_value(0.f, 0.f, 0.f);
	double current_frequency = frequency;
	double amplitude = 1.0;
	for (int octave = 0; octave < (octaves > 0 ? octaves : 0); ++octave) {
		const Vector3f sample = noised(point * static_cast<float>(current_frequency));
		const Vector3f term(
				sample.x,
				static_cast<float>(static_cast<double>(sample.y) * current_frequency),
				static_cast<float>(static_cast<double>(sample.z) * current_frequency)
		);
		noise_value += term * static_cast<float>(amplitude);
		amplitude *= gain;
		current_frequency *= lacunarity;
	}
	return noise_value;
}

inline double magnitude_sum(const int octaves, const double gain) {
	if (octaves <= 0) {
		return 0.0;
	}
	if (Math::is_equal_approx(gain, 1.0)) {
		return static_cast<double>(octaves);
	}
	return (1.0 - Math::pow(gain, static_cast<double>(octaves))) / (1.0 - gain);
}

// GDScript: `_gullies(point: Vector2, slope: Vector2) -> Vector3`.
inline Vector3f gullies(const Vector2f point, const Vector2f slope) {
	const Vector2f side_direction = Vector2f(-slope.y, slope.x) * static_cast<float>(TAU);
	const Vector2f integer_point(static_cast<float>(Math::floor(point.x)), static_cast<float>(Math::floor(point.y)));
	const Vector2f fractional_point(static_cast<float>(fract(point.x)), static_cast<float>(fract(point.y)));
	Vector3f height_and_slope(0.f, 0.f, 0.f);
	double weight_sum = 0.0;

	for (int i = -1; i < 3; ++i) {
		for (int j = -1; j < 3; ++j) {
			const Vector2f grid_offset(static_cast<float>(i), static_cast<float>(j));
			const Vector2f grid_point = integer_point + grid_offset;
			const Vector2f random_offset = hash2(grid_point) * 0.5f;
			const Vector2f cell_offset = fractional_point - grid_offset - random_offset;
			const double squared_distance = dot2(cell_offset, cell_offset);
			const double weight = maxf_gd(0.0, Math::exp(-squared_distance * 2.0) - 0.01111);
			weight_sum += weight;
			const double wave_input = dot2(cell_offset, side_direction);
			const double sin_wave = Math::sin(wave_input);
			const Vector3f contribution(
					static_cast<float>(Math::cos(wave_input)),
					static_cast<float>(-sin_wave * static_cast<double>(side_direction.x)),
					static_cast<float>(-sin_wave * static_cast<double>(side_direction.y))
			);
			height_and_slope += contribution * static_cast<float>(weight);
		}
	}
	if (weight_sum <= 0.0) {
		return Vector3f(0.f, 0.f, 0.f);
	}
	return height_and_slope / static_cast<float>(weight_sum);
}

// GDScript: `_erosion(point, height_and_slope, scale, strength, slope_power, cell_scale, octaves, gain, lacunarity)`.
inline Vector3f erosion(
		const Vector2f point,
		const Vector3f height_and_slope_in,
		const double scale,
		const double strength_in,
		const double slope_power,
		const double cell_scale,
		const int octaves,
		const double gain,
		const double lacunarity
) {
	Vector3f height_and_slope = height_and_slope_in;
	const Vector3f initial_height_and_slope = height_and_slope_in;
	double frequency = 1.0 / (scale * cell_scale);
	double amplitude = strength_in * scale;
	for (int octave = 0; octave < octaves; ++octave) {
		const Vector2f slope(height_and_slope.y, height_and_slope.z);
		const double slope_length_squared = dot2(slope, slope);
		Vector2f input_slope(0.f, 0.f);
		if (slope_length_squared > 0.0) {
			input_slope = slope * static_cast<float>(Math::pow(slope_length_squared, 0.5 * (slope_power - 1.0)));
		}
		const Vector3f gully = gullies(point * static_cast<float>(frequency), input_slope * static_cast<float>(cell_scale));
		const Vector3f term(
				gully.x,
				static_cast<float>(static_cast<double>(gully.y) * frequency),
				static_cast<float>(static_cast<double>(gully.z) * frequency)
		);
		height_and_slope += term * static_cast<float>(amplitude);
		amplitude *= gain;
		frequency *= lacunarity;
	}
	return height_and_slope - initial_height_and_slope;
}

// GDScript: `_heightmap(point: Vector2) -> float`.
inline double heightmap(const Params &p, const Vector2f point) {
	Vector3f noise_value = fractal_noise(
								   point,
								   p.height_tiles,
								   clamp_octaves(p.height_octaves),
								   p.height_lacunarity,
								   p.height_gain
						   ) *
			static_cast<float>(p.height_amp);
	noise_value = noise_value * 0.5f + Vector3f(0.5f, 0.0f, 0.0f);
	const double strength = p.erosion_strength *
			smoothstep(p.water_height - 0.1, p.water_height + 0.1, static_cast<double>(noise_value.x));
	const double scale = maxf_gd(p.erosion_scale, 0.000001);
	const double cell_scale = maxf_gd(p.erosion_cell_scale, 0.000001);
	const int octaves = clamp_octaves(p.erosion_octaves);
	const Vector3f eroded = erosion(
			point,
			noise_value,
			scale,
			strength,
			p.erosion_slope_power,
			cell_scale,
			octaves,
			p.erosion_gain,
			p.erosion_lacunarity
	);
	// GDScript: maxf(erosion_scale, 0.000001) * strength * _magnitude_sum(octaves, erosion_gain)
	const double erosion_magnitude = maxf_gd(p.erosion_scale, 0.000001) * strength * magnitude_sum(octaves, p.erosion_gain);
	const double offset = erosion_magnitude * p.erosion_height_offset;
	return static_cast<double>(noise_value.x) + static_cast<double>(eroded.x) + offset - p.output_height_center;
}

// GDScript: `ErodedTerrainHeightScriptNode.get_output_bounds()["height"]`.
inline math::Interval output_bounds(const Params &p) {
	double height_absolute_sum = 0.0;
	{
		double amplitude = 1.0;
		for (int octave = 0; octave < clamp_octaves(p.height_octaves); ++octave) {
			height_absolute_sum += amplitude;
			amplitude *= Math::abs(p.height_gain);
		}
	}
	double erosion_absolute_sum = 0.0;
	{
		double amplitude = 1.0;
		for (int octave = 0; octave < clamp_octaves(p.erosion_octaves); ++octave) {
			erosion_absolute_sum += amplitude;
			amplitude *= Math::abs(p.erosion_gain);
		}
	}
	const double base_bound = Math::abs(p.height_amp) * height_absolute_sum;
	const double erosion_bound =
			maxf_gd(p.erosion_scale, 0.000001) * Math::abs(p.erosion_strength) * erosion_absolute_sum;
	const double center = 0.5 - p.output_height_center;
	const double radius = base_bound + erosion_bound * (1.0 + Math::abs(p.erosion_height_offset));
	const double padding = 0.00001 * (1.0 + Math::abs(center) + radius);
	return math::Interval(
			static_cast<float>(center - radius - padding), static_cast<float>(center + radius + padding)
	);
}

inline bool is_finite_value(const double value) {
	return std::isfinite(value);
}

// Returns an empty string when the parameters satisfy the GDScript `validate_parameters` contract.
inline const char *validate_params(const Params &p) {
	const double finite_values[] = { p.height_tiles, p.height_amp, p.height_gain, p.height_lacunarity,
		p.erosion_scale, p.erosion_strength, p.erosion_slope_power, p.erosion_cell_scale,
		p.erosion_height_offset, p.erosion_gain, p.erosion_lacunarity, p.water_height,
		p.coordinate_scale, p.output_height_center };
	for (const double value : finite_values) {
		if (!is_finite_value(value)) {
			return "ErodedTerrainHeight parameters must be finite";
		}
	}
	if (!(p.height_tiles > 0.0 && p.height_octaves >= 0 && p.height_octaves <= 12 && p.erosion_scale > 0.0 &&
				p.erosion_strength >= 0.0 && p.erosion_cell_scale > 0.0 && p.erosion_octaves >= 0 &&
				p.erosion_octaves <= 12 && p.coordinate_scale > 0.0)) {
		return "ErodedTerrainHeight parameters are outside the supported range";
	}
	return "";
}

// Formats a value as a GLSL float literal.
inline std::string glsl_float_literal(const double value) {
	char buffer[64];
	std::snprintf(buffer, sizeof(buffer), "%.9g", value);
	std::string text(buffer);
	if (text.find_first_of(".eEnN") == std::string::npos) {
		text += ".0";
	}
	return text;
}

// Builds the GLSL code for the node with the parameter values as compile-time constants.
inline std::string build_glsl(const uint32_t node_id, const Params &p) {
	const std::string prefix = "eth" + std::to_string(node_id) + "_";
	std::string parameters;
	parameters += "const float ETH_height_tiles = " + glsl_float_literal(p.height_tiles) + ";\n";
	parameters += "const int ETH_height_octaves = " + std::to_string(p.height_octaves) + ";\n";
	parameters += "const float ETH_height_amp = " + glsl_float_literal(p.height_amp) + ";\n";
	parameters += "const float ETH_height_gain = " + glsl_float_literal(p.height_gain) + ";\n";
	parameters += "const float ETH_height_lacunarity = " + glsl_float_literal(p.height_lacunarity) + ";\n";
	parameters += "const float ETH_erosion_scale = " + glsl_float_literal(p.erosion_scale) + ";\n";
	parameters += "const float ETH_erosion_strength = " + glsl_float_literal(p.erosion_strength) + ";\n";
	parameters += "const float ETH_erosion_slope_power = " + glsl_float_literal(p.erosion_slope_power) + ";\n";
	parameters += "const float ETH_erosion_cell_scale = " + glsl_float_literal(p.erosion_cell_scale) + ";\n";
	parameters += "const float ETH_erosion_height_offset = " + glsl_float_literal(p.erosion_height_offset) + ";\n";
	parameters += "const int ETH_erosion_octaves = " + std::to_string(p.erosion_octaves) + ";\n";
	parameters += "const float ETH_erosion_gain = " + glsl_float_literal(p.erosion_gain) + ";\n";
	parameters += "const float ETH_erosion_lacunarity = " + glsl_float_literal(p.erosion_lacunarity) + ";\n";
	parameters += "const float ETH_water_height = " + glsl_float_literal(p.water_height) + ";\n";
	parameters += "const float ETH_coordinate_scale = " + glsl_float_literal(p.coordinate_scale) + ";\n";
	parameters += "const float ETH_output_height_center = " + glsl_float_literal(p.output_height_center) + ";\n";

	std::string code;
	for (const char *const *chunk = ERODED_TERRAIN_HEIGHT_GLSL_CHUNKS; *chunk != nullptr; ++chunk) {
		code += *chunk;
	}
	const std::string marker = "@@ETH_PARAMETERS@@";
	const size_t marker_position = code.find(marker);
	if (marker_position != std::string::npos) {
		code.replace(marker_position, marker.size(), parameters);
	}
	// Prefix every global identifier so that several node instances can share one shader.
	size_t position = 0;
	while ((position = code.find("ETH_", position)) != std::string::npos) {
		code.replace(position, 4, prefix);
		position += prefix.size();
	}
	return code;
}

// Reads the node parameters, in order, from a compile or shader-generation context.
template <typename TContext>
inline Params read_params(const TContext &ctx) {
	Params p;
	p.height_tiles = static_cast<double>(ctx.get_param(PARAM_HEIGHT_TILES));
	p.height_octaves = ctx.get_param(PARAM_HEIGHT_OCTAVES).operator int();
	p.height_amp = static_cast<double>(ctx.get_param(PARAM_HEIGHT_AMP));
	p.height_gain = static_cast<double>(ctx.get_param(PARAM_HEIGHT_GAIN));
	p.height_lacunarity = static_cast<double>(ctx.get_param(PARAM_HEIGHT_LACUNARITY));
	p.erosion_scale = static_cast<double>(ctx.get_param(PARAM_EROSION_SCALE));
	p.erosion_strength = static_cast<double>(ctx.get_param(PARAM_EROSION_STRENGTH));
	p.erosion_slope_power = static_cast<double>(ctx.get_param(PARAM_EROSION_SLOPE_POWER));
	p.erosion_cell_scale = static_cast<double>(ctx.get_param(PARAM_EROSION_CELL_SCALE));
	p.erosion_height_offset = static_cast<double>(ctx.get_param(PARAM_EROSION_HEIGHT_OFFSET));
	p.erosion_octaves = ctx.get_param(PARAM_EROSION_OCTAVES).operator int();
	p.erosion_gain = static_cast<double>(ctx.get_param(PARAM_EROSION_GAIN));
	p.erosion_lacunarity = static_cast<double>(ctx.get_param(PARAM_EROSION_LACUNARITY));
	p.water_height = static_cast<double>(ctx.get_param(PARAM_WATER_HEIGHT));
	p.coordinate_scale = static_cast<double>(ctx.get_param(PARAM_COORDINATE_SCALE));
	p.output_height_center = static_cast<double>(ctx.get_param(PARAM_OUTPUT_HEIGHT_CENTER));
	return p;
}

} // namespace eroded_terrain_height

// Registers the native ErodedTerrainHeight node (VoxelGraphFunction::NODE_ERODED_TERRAIN_HEIGHT).
inline void register_eroded_terrain_height_node(Span<NodeType> types) {
	using namespace eroded_terrain_height;
	typedef Runtime::ProcessBufferContext ProcessBufferContext;
	typedef Runtime::RangeAnalysisContext RangeAnalysisContext;

	NodeType &t = types[VoxelGraphFunction::NODE_ERODED_TERRAIN_HEIGHT];
	t.name = "ErodedTerrainHeight";
	t.category = CATEGORY_GENERATE;
	t.inputs.push_back(NodeType::Port("x", 0.f, VoxelGraphFunction::AUTO_CONNECT_X));
	t.inputs.push_back(NodeType::Port("z", 0.f, VoxelGraphFunction::AUTO_CONNECT_Z));
	t.outputs.push_back(NodeType::Port("height"));

	// Defaults equal the ErodedTerrainHeightScriptNode exports.
	t.params.push_back(NodeType::Param("height_tiles", Variant::FLOAT, 3.0));
	t.params.push_back(NodeType::Param("height_octaves", Variant::INT, 3));
	t.params.push_back(NodeType::Param("height_amp", Variant::FLOAT, 0.125));
	t.params.push_back(NodeType::Param("height_gain", Variant::FLOAT, 0.1));
	t.params.push_back(NodeType::Param("height_lacunarity", Variant::FLOAT, 2.0));
	t.params.push_back(NodeType::Param("erosion_scale", Variant::FLOAT, 0.1));
	t.params.push_back(NodeType::Param("erosion_strength", Variant::FLOAT, 0.32));
	t.params.push_back(NodeType::Param("erosion_slope_power", Variant::FLOAT, 0.6));
	t.params.push_back(NodeType::Param("erosion_cell_scale", Variant::FLOAT, 2.0));
	t.params.push_back(NodeType::Param("erosion_height_offset", Variant::FLOAT, -0.5));
	t.params.push_back(NodeType::Param("erosion_octaves", Variant::INT, 3));
	t.params.push_back(NodeType::Param("erosion_gain", Variant::FLOAT, 0.5));
	t.params.push_back(NodeType::Param("erosion_lacunarity", Variant::FLOAT, 2.0));
	t.params.push_back(NodeType::Param("water_height", Variant::FLOAT, 0.465));
	t.params.push_back(NodeType::Param("coordinate_scale", Variant::FLOAT, 0.00545001));
	t.params.push_back(NodeType::Param("output_height_center", Variant::FLOAT, 0.5));

	t.compile_func = [](CompileContext &ctx) {
		const Params p = read_params(ctx);
		const char *error = validate_params(p);
		if (error[0] != '\0') {
			ctx.make_error(error);
			return;
		}
		ctx.set_params(p);
	};

	t.process_buffer_func = [](ProcessBufferContext &ctx) {
		const Runtime::Buffer &x = ctx.get_input(0);
		const Runtime::Buffer &z = ctx.get_input(1);
		Runtime::Buffer &out = ctx.get_output(0);
		const Params &p = ctx.get_params<Params>();
		const double coordinate_scale = p.coordinate_scale;
		for (unsigned int i = 0; i < out.size; ++i) {
			// GDScript: Vector2(x, z) * coordinate_scale, with the scalar narrowed to real_t.
			const Vector2f point = Vector2f(x.data[i], z.data[i]) * static_cast<float>(coordinate_scale);
			out.data[i] = static_cast<float>(heightmap(p, point));
		}
	};

	t.range_analysis_func = [](RangeAnalysisContext &ctx) {
		const Params &p = ctx.get_params<Params>();
		ctx.set_output(0, output_bounds(p));
	};

	t.shader_gen_func = [](ShaderGenContext &ctx) {
		const Params p = read_params(ctx);
		if (validate_params(p)[0] != '\0') {
			ctx.make_error("ErodedTerrainHeight parameters are invalid");
			return;
		}
		const std::string function_name = "eth" + std::to_string(ctx.get_node_id()) + "_generate";
		ctx.require_lib_code(function_name.c_str(), build_glsl(ctx.get_node_id(), p).c_str());
		ctx.add_format(
				"{}({}, {}, {});\n",
				function_name.c_str(),
				ctx.get_input_name(0),
				ctx.get_input_name(1),
				ctx.get_output_name(0)
		);
	};
}

} // namespace zylann::voxel::pg

#endif // VOXEL_GRAPH_NODES_ERODED_TERRAIN_HEIGHT_H
