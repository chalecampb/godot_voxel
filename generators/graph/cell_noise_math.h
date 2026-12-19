#ifndef VOXEL_GRAPH_CELL_NOISE_MATH_H
#define VOXEL_GRAPH_CELL_NOISE_MATH_H

#include "hash_value_noise.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace zylann::voxel::pg {

// Parameters of SlopeCellNoise2D (requirement WRLD-36). Field order matches the node's parameter order.
struct SlopeCellNoiseParams {
	int32_t octaves;
	float frequency;
	float gain;
	float lacunarity;
	float offset_x;
	float offset_z;
	float amplitude;
	float direction_exponent;
	float direction_floor;
	float slope_feedback;
	float jitter;
	float salt_x;
	float salt_y;
};

// Parameters of HashCellular2D (requirement WRLD-36)
struct HashCellularParams {
	float jitter;
	float margin;
	float salt_x;
	float salt_y;
};

inline bool is_finite_float(float v) {
	return std::isfinite(v);
}

inline bool is_valid_slope_cell_noise_params(const SlopeCellNoiseParams &p) {
	if (p.octaves < 1 || p.octaves > 8) {
		return false;
	}
	if (!(is_finite_float(p.frequency) && p.frequency > 0.f)) {
		return false;
	}
	if (!(is_finite_float(p.gain) && is_finite_float(p.lacunarity) && p.lacunarity > 0.f)) {
		return false;
	}
	if (!(is_finite_float(p.offset_x) && is_finite_float(p.offset_z) && is_finite_float(p.amplitude))) {
		return false;
	}
	if (!(is_finite_float(p.direction_exponent) && is_finite_float(p.direction_floor) && p.direction_floor >= 0.f)) {
		return false;
	}
	// A negative exponent with a zero floor would divide by zero at a zero slope
	if (p.direction_exponent < 0.f && !(p.direction_floor > 0.f)) {
		return false;
	}
	if (!is_finite_float(p.slope_feedback)) {
		return false;
	}
	if (!(p.jitter >= 0.f && p.jitter <= 1.f)) {
		return false;
	}
	return is_finite_float(p.salt_x) && is_finite_float(p.salt_y);
}

// Slope-driven cell noise: each octave is a weighted mean of cosines over a 3x3 jittered cell neighbourhood, with the
// phase direction taken from the local slope, which itself is updated by the octave's gradient (see WRLD-36 design).
inline float slope_cell_noise_2d(
		const SlopeCellNoiseParams &p,
		float x,
		float z,
		float slope_x,
		float slope_z,
		float strength
) {
	constexpr float TAU = 6.2831853f;
	constexpr float WEIGHT_CUTOFF = 0.01111f;
	constexpr float MIN_WEIGHT_SUM = 0.001f;
	float height = 0.f;
	float amp = p.amplitude * strength;
	float freq = p.frequency;
	float sx = slope_x;
	float sz = slope_z;
	for (int32_t octave = 0; octave < p.octaves; ++octave) {
		const float k = std::pow(std::max(sx * sx + sz * sz, p.direction_floor), p.direction_exponent);
		const float dirx = sx * k;
		const float dirz = sz * k;
		const float sidex = -dirz * TAU;
		const float sidez = dirx * TAU;
		const float qx = x * freq + p.offset_x;
		const float qz = z * freq + p.offset_z;
		if (!(std::abs(qx) < 1e7f && std::abs(qz) < 1e7f)) {
			break;
		}
		const float cx = std::floor(qx);
		const float cz = std::floor(qz);
		const float fx = qx - cx;
		const float fz = qz - cz;
		float sum = 0.f;
		float gx = 0.f;
		float gz = 0.f;
		float weights = 0.f;
		for (int a = -1; a <= 1; ++a) {
			for (int b = -1; b <= 1; ++b) {
				const float hx = cx + float(a);
				const float hz = cz + float(b);
				const float rx = (fx - float(a)) - hash_value_noise_lattice(hx, hz) * p.jitter;
				const float rz = (fz - float(b)) - hash_value_noise_lattice(hx + p.salt_x, hz + p.salt_y) * p.jitter;
				const float w = std::max(0.f, std::exp(-(rx * rx + rz * rz) * 2.f) - WEIGHT_CUTOFF);
				const float phase = rx * sidex + rz * sidez;
				sum += std::cos(phase) * w;
				gx += -std::sin(phase) * sidex * w;
				gz += -std::sin(phase) * sidez * w;
				weights += w;
			}
		}
		const float d = std::max(weights, MIN_WEIGHT_SUM);
		height += (sum / d) * amp;
		sx += (gx / d) * amp * freq * p.slope_feedback;
		sz += (gz / d) * amp * freq * p.slope_feedback;
		amp *= p.gain;
		freq *= p.lacunarity;
	}
	return height;
}

// Output range of slope_cell_noise_2d for strength in [strength_min, strength_max]. Each octave contributes
// amplitude * strength * gain^i times a weighted mean of cosines, which is bounded by 1 in magnitude.
inline void slope_cell_noise_range(
		const SlopeCellNoiseParams &p,
		float strength_min,
		float strength_max,
		float &out_min,
		float &out_max
) {
	if (!(is_finite_float(strength_min) && is_finite_float(strength_max))) {
		out_min = -std::numeric_limits<float>::infinity();
		out_max = std::numeric_limits<float>::infinity();
		return;
	}
	const float strength_abs = std::max(std::abs(strength_min), std::abs(strength_max));
	float series = 0.f;
	float term = 1.f;
	for (int32_t i = 0; i < p.octaves; ++i) {
		series += term;
		term *= std::abs(p.gain);
	}
	const float bound = std::abs(p.amplitude) * strength_abs * series;
	out_min = -bound;
	out_max = bound;
}

inline bool is_valid_hash_cellular_params(const HashCellularParams &p) {
	return is_finite_float(p.jitter) && is_finite_float(p.margin) && is_finite_float(p.salt_x) &&
			is_finite_float(p.salt_y) && p.jitter >= 0.f && p.margin >= 0.f && p.margin + p.jitter <= 1.f;
}

// Nearest (f1) and second nearest (f2) squared distances to jittered points, one per 3x3 cell around the input.
// Inputs with |x| or |y| >= 1e7 give 0 for both outputs.
inline void hash_cellular_2d(const HashCellularParams &p, float x, float y, float &out_f1, float &out_f2) {
	if (!(std::abs(x) < 1e7f && std::abs(y) < 1e7f)) {
		out_f1 = 0.f;
		out_f2 = 0.f;
		return;
	}
	const float cx = std::floor(x);
	const float cy = std::floor(y);
	const float fx = x - cx;
	const float fy = y - cy;
	float f1 = 10.f;
	float f2 = 10.f;
	for (int a = -1; a <= 1; ++a) {
		for (int b = -1; b <= 1; ++b) {
			const float hx = cx + float(a);
			const float hy = cy + float(b);
			const float dx = ((float(a) + p.margin) + p.jitter * hash_value_noise_lattice(hx, hy)) - fx;
			const float dy = ((float(b) + p.margin) + p.jitter * hash_value_noise_lattice(hx + p.salt_x, hy + p.salt_y)) - fy;
			const float v = dx * dx + dy * dy;
			if (v < f1) {
				f2 = f1;
				f1 = v;
			} else if (v < f2) {
				f2 = v;
			}
		}
	}
	out_f1 = f1;
	out_f2 = f2;
}

// Upper bounds of hash_cellular_2d outputs for any input. f1 <= 2e^2 and f2 <= (1 + margin + jitter)^2 + e^2, with
// e = max(margin + jitter, 1 - margin). The lower bound is 0 for both.
inline float hash_cellular_output_max(const HashCellularParams &p, bool second_output) {
	const float e = std::max(p.margin + p.jitter, 1.f - p.margin);
	if (second_output) {
		const float m = 1.f + p.margin + p.jitter;
		return m * m + e * e;
	}
	return 2.f * e * e;
}

} // namespace zylann::voxel::pg

#endif // VOXEL_GRAPH_CELL_NOISE_MATH_H
