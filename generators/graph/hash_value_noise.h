#ifndef VOXEL_GRAPH_HASH_VALUE_NOISE_H
#define VOXEL_GRAPH_HASH_VALUE_NOISE_H

#include <cmath>
#include <cstdint>

namespace zylann::voxel::pg {

// Integer lattice hash for value noise (requirement WRLD-33). Lattice coordinates are quantised to 1/16 and hashed
// with 32-bit integer arithmetic, so CPU and GPU produce identical bits. The GLSL twin is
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

} // namespace zylann::voxel::pg

#endif // VOXEL_GRAPH_HASH_VALUE_NOISE_H
