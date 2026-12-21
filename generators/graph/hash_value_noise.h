#ifndef VOXEL_GRAPH_HASH_VALUE_NOISE_H
#define VOXEL_GRAPH_HASH_VALUE_NOISE_H

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace zylann::voxel::pg {

// Integer lattice hash for value noise (requirement WRLD-33). Lattice coordinates are quantised to 1/16 and hashed
// with 32-bit integer arithmetic, so the lattice values are bit-identical on CPU and GPU. Interpolated results are
// floating point and may differ slightly between devices. Valid domain: finite inputs with |x|, |y| < 2^27, so that
// `floor(p * 16)` fits in int32. Other inputs are undefined on both CPU and GLSL. The GLSL twin is
// `vg_hash_value_noise_lattice` in noise.h; keep both in sync.
inline float hash_value_noise_lattice(float px, float py) {
	const uint32_t x = uint32_t(int32_t(std::floor(px * 16.f)));
	const uint32_t y = uint32_t(int32_t(std::floor(py * 16.f)));
	uint32_t h = (x * 0x8da6b343u) ^ (y * 0xd8163841u);
	h = (h ^ (h >> 13u)) * 0x5bd1e995u;
	h ^= h >> 15u;
	return float(h >> 8u) / 16777216.f;
}

// GLSL-style mix(a, b, t)
inline float hash_value_noise_mix(float a, float b, float t) {
	return a * (1.f - t) + b * t;
}

// Value noise with partial derivatives. Interpolation uses the smoothstep weight u = f*f*(3-2f) and its derivative.
inline void hash_value_noise_2d(float x, float y, float &out_value, float &out_dx, float &out_dy) {
	const float ix = std::floor(x);
	const float iy = std::floor(y);
	const float fx = x - ix;
	const float fy = y - iy;
	const float ux = fx * fx * (3.f - 2.f * fx);
	const float uy = fy * fy * (3.f - 2.f * fy);
	const float dux = 6.f * fx * (1.f - fx);
	const float duy = 6.f * fy * (1.f - fy);
	const float a = hash_value_noise_lattice(ix, iy);
	const float b = hash_value_noise_lattice(ix + 1.f, iy);
	const float c = hash_value_noise_lattice(ix, iy + 1.f);
	const float d = hash_value_noise_lattice(ix + 1.f, iy + 1.f);
	out_value = hash_value_noise_mix(hash_value_noise_mix(a, b, ux), hash_value_noise_mix(c, d, ux), uy);
	out_dx = dux * hash_value_noise_mix(b - a, d - c, uy);
	out_dy = duy * hash_value_noise_mix(c - a, d - b, ux);
}

// Conservative output ranges for an input box [x0, x1] x [y0, y1]. Value noise is a convex combination of the lattice
// corners from floor(min) to floor(max) + 1, so the value range is the min and max of those corners. Derivatives are
// bounded by 1.5 times the corner spread. The corner range is widened by a small tolerance for float32 rounding in
// `mix`. Boxes with more than 64 corners per axis, or with non-finite or reversed bounds, use the full range.
inline void hash_value_noise_range(
		float x0,
		float x1,
		float y0,
		float y1,
		float &out_min,
		float &out_max,
		float &out_deriv_bound
) {
	constexpr float MAX_CORNERS_PER_AXIS = 64.f;
	constexpr float ROUNDING_TOLERANCE = 1e-6f;

	out_min = 0.f;
	out_max = 1.f;
	out_deriv_bound = 1.5f;

	// Beyond 2^24, float steps of 1 no longer advance and corner coordinates are no longer exact, so use the full range
	constexpr float MAX_EXACT_COORDINATE = 16777216.f;
	if (!(std::isfinite(x0) && std::isfinite(x1) && std::isfinite(y0) && std::isfinite(y1)) || x0 > x1 || y0 > y1 ||
			std::abs(x0) >= MAX_EXACT_COORDINATE || std::abs(x1) >= MAX_EXACT_COORDINATE ||
			std::abs(y0) >= MAX_EXACT_COORDINATE || std::abs(y1) >= MAX_EXACT_COORDINATE) {
		return;
	}
	// Corner counts use integers, so the loops always terminate
	const int64_t ix0 = static_cast<int64_t>(std::floor(x0));
	const int64_t ix1 = static_cast<int64_t>(std::floor(x1)) + 1;
	const int64_t iy0 = static_cast<int64_t>(std::floor(y0));
	const int64_t iy1 = static_cast<int64_t>(std::floor(y1)) + 1;
	if (ix1 - ix0 > static_cast<int64_t>(MAX_CORNERS_PER_AXIS) ||
			iy1 - iy0 > static_cast<int64_t>(MAX_CORNERS_PER_AXIS)) {
		return;
	}

	float corner_min = 1.f;
	float corner_max = 0.f;
	for (int64_t j = iy0; j <= iy1; ++j) {
		for (int64_t i = ix0; i <= ix1; ++i) {
			const float v = hash_value_noise_lattice(static_cast<float>(i), static_cast<float>(j));
			corner_min = v < corner_min ? v : corner_min;
			corner_max = v > corner_max ? v : corner_max;
		}
	}
	out_min = std::max(0.f, corner_min - ROUNDING_TOLERANCE);
	out_max = std::min(1.f, corner_max + ROUNDING_TOLERANCE);
	out_deriv_bound = 1.5f * (corner_max - corner_min) + ROUNDING_TOLERANCE;
}

} // namespace zylann::voxel::pg

#endif // VOXEL_GRAPH_HASH_VALUE_NOISE_H
