#ifndef VOXEL_GRAPH_PLANE_ENVELOPE_H
#define VOXEL_GRAPH_PLANE_ENVELOPE_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace zylann::voxel::pg {

// Peak data for PlaneEnvelope2D (requirement WRLD-36). Flat layout, stride 2 + 3 * planes_per_peak per peak:
// cx, cz, then (h0, kx, kz) for each plane. Owned by the compiled node and freed with the program.
struct PlaneEnvelopeData {
	std::vector<float> values;
};

// POD parameters passed to the runtime. `data` is owned by the compiled program.
struct PlaneEnvelopeParams {
	int32_t planes_per_peak;
	int32_t peak_count;
	float floor;
	const PlaneEnvelopeData *data;
};

constexpr int32_t PLANE_ENVELOPE_MAX_PLANES = 16;
constexpr int32_t PLANE_ENVELOPE_MAX_PEAKS = 256;

inline int32_t plane_envelope_stride(int32_t planes_per_peak) {
	return 2 + 3 * planes_per_peak;
}

// Returns an empty string when the values are valid, otherwise a reason. The floor and every value must be finite.
inline bool is_valid_plane_envelope_input(int32_t planes_per_peak, float floor, const std::vector<float> &values) {
	if (planes_per_peak < 1 || planes_per_peak > PLANE_ENVELOPE_MAX_PLANES) {
		return false;
	}
	if (!std::isfinite(floor)) {
		return false;
	}
	const size_t stride = size_t(plane_envelope_stride(planes_per_peak));
	if (values.size() % stride != 0) {
		return false;
	}
	if (values.size() / stride > size_t(PLANE_ENVELOPE_MAX_PEAKS)) {
		return false;
	}
	for (float v : values) {
		if (!std::isfinite(v)) {
			return false;
		}
	}
	return true;
}

// Height is the maximum over peaks of each peak's lower envelope (minimum over its planes), floored at `floor`.
// Outputs the height and the gradient of the plane that attains it, with ties keeping the earlier plane or peak.
inline void plane_envelope_2d(const PlaneEnvelopeParams &p, float x, float z, float &out_h, float &out_dx, float &out_dz) {
	float env = p.floor;
	float ex = 0.f;
	float ez = 0.f;
	const float *v = p.data->values.data();
	const int32_t stride = plane_envelope_stride(p.planes_per_peak);
	for (int32_t peak = 0; peak < p.peak_count; ++peak) {
		const float *b = v + peak * stride;
		const float px = x - b[0];
		const float pz = z - b[1];
		const float *pl = b + 2;
		float h = pl[0] + pl[1] * px + pl[2] * pz;
		float gx = pl[1];
		float gz = pl[2];
		for (int32_t j = 1; j < p.planes_per_peak; ++j) {
			const float *q = pl + 3 * j;
			const float w = q[0] + q[1] * px + q[2] * pz;
			if (w < h) {
				h = w;
				gx = q[1];
				gz = q[2];
			}
		}
		if (h > env) {
			env = h;
			ex = gx;
			ez = gz;
		}
	}
	out_h = env;
	out_dx = ex;
	out_dz = ez;
}

// Conservative ranges for an input box. Each plane is linear, so its min and max over the box are at the corners.
// Peak low is the smallest plane low, peak high the smallest plane high. Height is floored at `floor` and widened by
// a small tolerance. The gradient ranges include zero because the floor can be the output.
inline void plane_envelope_range(
		const PlaneEnvelopeParams &p,
		float x0,
		float x1,
		float z0,
		float z1,
		float &out_h_min,
		float &out_h_max,
		float &out_dx_min,
		float &out_dx_max,
		float &out_dz_min,
		float &out_dz_max
) {
	constexpr float TOLERANCE = 1e-3f;
	const float *v = p.data->values.data();
	const int32_t stride = plane_envelope_stride(p.planes_per_peak);

	float grad_x_min = 0.f;
	float grad_x_max = 0.f;
	float grad_z_min = 0.f;
	float grad_z_max = 0.f;
	float env_low = p.floor;
	float env_high = p.floor;
	const bool finite_box = std::isfinite(x0) && std::isfinite(x1) && std::isfinite(z0) && std::isfinite(z1);

	for (int32_t peak = 0; peak < p.peak_count; ++peak) {
		const float *b = v + peak * stride;
		const float *pl = b + 2;
		float peak_low = std::numeric_limits<float>::infinity();
		float peak_high = std::numeric_limits<float>::infinity();
		for (int32_t j = 0; j < p.planes_per_peak; ++j) {
			const float *q = pl + 3 * j;
			const float kx = q[1];
			const float kz = q[2];
			grad_x_min = std::min(grad_x_min, kx);
			grad_x_max = std::max(grad_x_max, kx);
			grad_z_min = std::min(grad_z_min, kz);
			grad_z_max = std::max(grad_z_max, kz);
			if (!finite_box) {
				continue;
			}
			const float pxa = x0 - b[0];
			const float pxb = x1 - b[0];
			const float pza = z0 - b[1];
			const float pzb = z1 - b[1];
			const float lo = q[0] + std::min(kx * pxa, kx * pxb) + std::min(kz * pza, kz * pzb);
			const float hi = q[0] + std::max(kx * pxa, kx * pxb) + std::max(kz * pza, kz * pzb);
			peak_low = std::min(peak_low, lo);
			peak_high = std::min(peak_high, hi);
		}
		if (finite_box) {
			env_low = std::max(env_low, peak_low);
			env_high = std::max(env_high, peak_high);
		}
	}

	if (finite_box) {
		out_h_min = env_low - TOLERANCE;
		out_h_max = env_high + TOLERANCE;
	} else {
		out_h_min = p.floor;
		out_h_max = std::numeric_limits<float>::infinity();
	}
	out_dx_min = grad_x_min;
	out_dx_max = grad_x_max;
	out_dz_min = grad_z_min;
	out_dz_max = grad_z_max;
}

} // namespace zylann::voxel::pg

#endif // VOXEL_GRAPH_PLANE_ENVELOPE_H
