// Generated from content/world/eroded_terrain_height.gdshaderinc (Alex Campbell, all rights reserved).
// Identifiers are prefixed with ETH_ and parameters are inserted at the @@ETH_PARAMETERS@@ marker.
// Keep in sync with the GDScript reference and the shader include.
#ifndef VOXEL_GRAPH_NODES_ERODED_TERRAIN_HEIGHT_GLSL_H
#define VOXEL_GRAPH_NODES_ERODED_TERRAIN_HEIGHT_GLSL_H

namespace zylann::voxel::pg {

// Zero-terminated list of string chunks, concatenated when generating shader code.
static const char *const ERODED_TERRAIN_HEIGHT_GLSL_CHUNKS[] = {
R"GLSL(@@ETH_PARAMETERS@@
const float ETH_TAU = 6.28318530717958;

struct ETH_SgnFloatPair {
	float high;
	float low;
};

ETH_SgnFloatPair ETH_sgn_pair_from_float(float value) {
	return ETH_SgnFloatPair(value, 0.0);
}

ETH_SgnFloatPair ETH_sgn_two_sum(float a, float b) {
	precise float sum = a + b;
	precise float b_virtual = sum - a;
	precise float sum_minus_b_virtual = sum - b_virtual;
	precise float a_roundoff = a - sum_minus_b_virtual;
	precise float b_roundoff = b - b_virtual;
	precise float error = a_roundoff + b_roundoff;
	return ETH_SgnFloatPair(sum, error);
}

ETH_SgnFloatPair ETH_sgn_pair_add(ETH_SgnFloatPair a, ETH_SgnFloatPair b);
float ETH_sgn_pair_to_float(ETH_SgnFloatPair value);

ETH_SgnFloatPair ETH_sgn_two_product(float a, float b) {
	precise float product = a * b;
	precise float error = fma(a, b, -product);
	if (error == 0.0) {
		// Some shader compilers contract the residual expression; reconstruct it
		// from exact mantissa splits when FMA cannot expose the rounded-product error.
		precise float a_high = uintBitsToFloat(floatBitsToUint(a) & 0xfffff000u);
		precise float a_low = a - a_high;
		precise float b_high = uintBitsToFloat(floatBitsToUint(b) & 0xfffff000u);
		precise float b_low = b - b_high;
		precise float high_product = a_high * b_high;
		precise float high_error = high_product - product;
		precise float high_low_product = a_high * b_low;
		precise float low_high_product = a_low * b_high;
		precise float low_product = a_low * b_low;
		ETH_SgnFloatPair compensated_error = ETH_sgn_pair_from_float(high_error);
		compensated_error = ETH_sgn_pair_add(compensated_error, ETH_sgn_pair_from_float(high_low_product));
		compensated_error = ETH_sgn_pair_add(compensated_error, ETH_sgn_pair_from_float(low_high_product));
		compensated_error = ETH_sgn_pair_add(compensated_error, ETH_sgn_pair_from_float(low_product));
		error = ETH_sgn_pair_to_float(compensated_error);
	}
	return ETH_SgnFloatPair(product, error);
}

ETH_SgnFloatPair ETH_sgn_pair_normalize(ETH_SgnFloatPair value) {
	return ETH_sgn_two_sum(value.high, value.low);
}

ETH_SgnFloatPair ETH_sgn_pair_add(ETH_SgnFloatPair a, ETH_SgnFloatPair b) {
	ETH_SgnFloatPair leading = ETH_sgn_two_sum(a.high, b.high);
	precise float trailing = leading.low + a.low;
	trailing = trailing + b.low;
	return ETH_sgn_pair_normalize(ETH_SgnFloatPair(leading.high, trailing));
}

ETH_SgnFloatPair ETH_sgn_pair_subtract(ETH_SgnFloatPair a, ETH_SgnFloatPair b) {
	return ETH_sgn_pair_add(a, ETH_SgnFloatPair(-b.high, -b.low));
}

ETH_SgnFloatPair ETH_sgn_pair_multiply(ETH_SgnFloatPair a, ETH_SgnFloatPair b) {
	ETH_SgnFloatPair product = ETH_sgn_two_product(a.high, b.high);
	product = ETH_sgn_pair_add(product, ETH_sgn_two_product(a.high, b.low));
	product = ETH_sgn_pair_add(product, ETH_sgn_two_product(a.low, b.high));
	product = ETH_sgn_pair_add(product, ETH_sgn_two_product(a.low, b.low));
	return ETH_sgn_pair_normalize(product);
}

ETH_SgnFloatPair ETH_sgn_pair_fraction(ETH_SgnFloatPair value) {
	precise float high_integer_part = floor(value.high);
	precise float low_integer_part = trunc(value.low);
	precise float high_fraction = value.high - high_integer_part;
	precise float low_fraction = value.low - low_integer_part;
	ETH_SgnFloatPair fraction = ETH_SgnFloatPair(high_fraction, low_fraction);
	if (fraction.high < 0.0 || (fraction.high == 0.0 && fraction.low < 0.0)) {
		fraction = ETH_sgn_pair_add(fraction, ETH_SgnFloatPair(1.0, 0.0));
	} else if (
		fraction.high > 1.0 || (fraction.high == 1.0 && fraction.low >= 0.0)
	) {
		fraction = ETH_sgn_pair_subtract(fraction, ETH_SgnFloatPair(1.0, 0.0));
	}
	return fraction;
}

float ETH_sgn_pair_to_float(ETH_SgnFloatPair value) {
	precise float rounded = value.high + value.low;
	return rounded;
}

vec2 ETH_hash2(vec2 x) {
	const vec2 k = vec2(0.3183099, 0.3678794);
	// Preserve the CPU reference's rounded Vector2 mix, then compensate its
	// scalar hash polynomial through nested fract boundaries before float32 output.
	precise vec2 scaled = x * k;
	precise vec2 mixed = scaled + k.yx;
	ETH_SgnFloatPair mixed_x = ETH_sgn_pair_from_float(mixed.x);
	ETH_SgnFloatPair mixed_y = ETH_sgn_pair_from_float(mixed.y);
	ETH_SgnFloatPair sum = ETH_sgn_pair_add(mixed_x, mixed_y);
	ETH_SgnFloatPair product = ETH_sgn_pair_multiply(mixed_x, mixed_y);
	ETH_SgnFloatPair hash_fraction = ETH_sgn_pair_fraction(ETH_sgn_pair_multiply(product, sum));
	ETH_SgnFloatPair x_fraction = ETH_sgn_pair_fraction(
		ETH_sgn_pair_multiply(ETH_sgn_pair_from_float(16.0 * k.x), hash_fraction)
	);
	ETH_SgnFloatPair y_fraction = ETH_sgn_pair_fraction(
		ETH_sgn_pair_multiply(ETH_sgn_pair_from_float(16.0 * k.y), hash_fraction)
	);
	ETH_SgnFloatPair x_result = ETH_sgn_pair_subtract(
		ETH_sgn_pair_multiply(ETH_sgn_pair_from_float(2.0), x_fraction),
		ETH_sgn_pair_from_float(1.0)
	);
	ETH_SgnFloatPair y_result = ETH_sgn_pair_subtract(
		ETH_sgn_pair_multiply(ETH_sgn_pair_from_float(2.0), y_fraction),
		ETH_sgn_pair_from_float(1.0)
	);
	return vec2(ETH_sgn_pair_to_float(x_result), ETH_sgn_pair_to_float(y_result));
}

vec3 ETH_noised(vec2 p) {
	vec2 i = floor(p);
	vec2 f = fract(p);
	vec2 u = f * f * f * (f * (f * 6.0 - 15.0) + 10.0);
	vec2 du = 30.0 * f * f * (f * (f - 2.0) + 1.0);

	vec2 ga = ETH_hash2(i);
	vec2 gb = ETH_hash2(i + vec2(1.0, 0.0));
	vec2 gc = ETH_hash2(i + vec2(0.0, 1.0));
	vec2 gd = ETH_hash2(i + vec2(1.0, 1.0));

	float va = dot(ga, f);
	float vb = dot(gb, f - vec2(1.0, 0.0));
	float vc = dot(gc, f - vec2(0.0, 1.0));
	float vd = dot(gd, f - vec2(1.0, 1.0));
	float corner_delta = va - vb - vc + vd;

	return vec3(
		va + u.x * (vb - va) + u.y * (vc - va) + u.x * u.y * corner_delta,
		ga + u.x * (gb - ga) + u.y * (gc - ga) + u.x * u.y * (ga - gb - gc + gd)
			+ du * (u.yx * corner_delta + vec2(vb, vc) - va)
	);
}
)GLSL",
R"GLSL(vec3 ETH_fractal_noise(vec2 p, float freq, int octaves, float lacunarity, float gain) {
	vec3 n = vec3(0.0);
	float nf = freq;
	float na = 1.0;
	for (int i = 0; i < 12; i++) {
		if (i >= octaves) {
			break;
		}
		n += ETH_noised(p * nf) * na * vec3(1.0, nf, nf);
		na *= gain;
		nf *= lacunarity;
	}
	return n;
}

float ETH_magnitude_sum(int octaves, float gain) {
	if (octaves <= 0) {
		return 0.0;
	}
	if (abs(gain - 1.0) < 0.000001) {
		return float(octaves);
	}
	return (1.0 - pow(gain, float(octaves))) / (1.0 - gain);
}

vec3 ETH_gullies(vec2 p, vec2 slope) {
	vec2 side_dir = slope.yx * vec2(-1.0, 1.0) * ETH_TAU;
	vec2 p_int = floor(p);
	vec2 p_frac = fract(p);
	vec3 height_and_slope = vec3(0.0);
	float weight_sum = 0.0;

	for (int i = -1; i <= 2; i++) {
		for (int j = -1; j <= 2; j++) {
			vec2 grid_offset = vec2(float(i), float(j));
			vec2 grid_point = p_int + grid_offset;
			vec2 random_offset = ETH_hash2(grid_point) * 0.5;
			vec2 vector_from_cell_point = p_frac - grid_offset - random_offset;
			float sqr_dist = dot(vector_from_cell_point, vector_from_cell_point);
			float weight = max(0.0, exp(-sqr_dist * 2.0) - 0.01111);

			weight_sum += weight;
			float wave_input = dot(vector_from_cell_point, side_dir);
			height_and_slope += vec3(cos(wave_input), -sin(wave_input) * side_dir) * weight;
		}
	}
	return weight_sum <= 0.0 ? vec3(0.0) : height_and_slope / weight_sum;
}

vec3 ETH_apply_erosion(vec2 p, vec3 height_and_slope, float scale, float strength, float slope_power, float cell_scale, int octaves, float gain, float lacunarity) {
	vec3 initial_height_and_slope = height_and_slope;
	float freq = 1.0 / (scale * cell_scale);
	strength *= scale;

	for (int i = 0; i < 12; i++) {
		if (i >= octaves) {
			break;
		}
		float sqr_len = dot(height_and_slope.yz, height_and_slope.yz);
		vec2 input_slope = vec2(0.0);
		if (sqr_len > 0.0) {
			input_slope = height_and_slope.yz * pow(sqr_len, 0.5 * (slope_power - 1.0));
		}
		height_and_slope += ETH_gullies(p * freq, input_slope * cell_scale) * strength * vec3(1.0, freq, freq);
		strength *= gain;
		freq *= lacunarity;
	}
	return height_and_slope - initial_height_and_slope;
}

float ETH_heightmap(vec2 p) {
	vec3 n = ETH_fractal_noise(p, ETH_height_tiles, min(max(ETH_height_octaves, 0), 12), ETH_height_lacunarity, ETH_height_gain) * ETH_height_amp;
	n = n * 0.5 + vec3(0.5, 0.0, 0.0);
	float strength = ETH_erosion_strength * smoothstep(ETH_water_height - 0.1, ETH_water_height + 0.1, n.x);
	float scale = max(ETH_erosion_scale, 0.000001);
	float cell_scale = max(ETH_erosion_cell_scale, 0.000001);
	int octaves = min(max(ETH_erosion_octaves, 0), 12);
	vec3 h = ETH_apply_erosion(p, n, scale, strength, ETH_erosion_slope_power, cell_scale, octaves, ETH_erosion_gain, ETH_erosion_lacunarity);
	float erosion_magnitude = scale * strength * ETH_magnitude_sum(octaves, ETH_erosion_gain);
	float offset = erosion_magnitude * ETH_erosion_height_offset;
	return n.x + h.x + offset - ETH_output_height_center;
}

void ETH_generate(float x, float z, out float height) {
	vec2 p = vec2(x, z) * ETH_coordinate_scale;
	height = ETH_heightmap(p);
}
)GLSL",
nullptr };

} // namespace zylann::voxel::pg

#endif // VOXEL_GRAPH_NODES_ERODED_TERRAIN_HEIGHT_GLSL_H
