// thrust_cone.hpp
// Physical acceleration envelope of a multicopter, shared by the position MPC (TinyMPC slack update), CMPC and DFBC.
//
// NED, e3 = (0, 0, 1) down. For a total commanded acceleration a, the specific thrust is f = a - g e3. With
// s = (a_x, a_y), r = |s| and t = g - a_z (the upward thrust component), the envelope is
//   C = { r <= mu t  (tilt <= theta_max, mu = tan theta_max),  t >= t_min  (minimum vertical thrust),
//         r^2 + t^2 <= f_max^2  (maximum thrust) },
// the intersection of a second-order cone, a half-space and a ball, so it is convex. It is symmetric about the vertical,
// so the Euclidean projection keeps the horizontal direction s/|s| and reduces to projecting (r, t) onto a fixed convex
// region of the half-plane r >= 0. That projection has a closed form: the nearest of the projections onto the three
// boundary pieces (cone edge, floor, thrust cap).

#pragma once

#include <cmath>

namespace thrust_cone
{

static constexpr float kGravity = 9.80665f;

struct Limits {
	float mu{1.f};      // tan(theta_max)
	float t_min{4.9f};  // minimum upward thrust component [m/s^2]
	float f_max{19.6f}; // maximum thrust magnitude [m/s^2]
};

// Limits from the controller parameters: tilt [rad], minimum and maximum thrust in multiples of g.
inline Limits makeLimits(float max_tilt_rad, float min_thrust_g, float max_thrust_g)
{
	Limits lim;
	lim.mu = tanf(fmaxf(fminf(max_tilt_rad, 1.4f), 0.f));
	lim.t_min = fmaxf(min_thrust_g, 0.f) * kGravity;
	lim.f_max = fmaxf(max_thrust_g * kGravity, lim.t_min); // never empty
	return lim;
}

// Project (r0, t0), r0 >= 0, onto the region; returns true if the point moved.
inline bool projectRT(float r0, float t0, const Limits &lim, float &r, float &t)
{
	const float mu = lim.mu;
	const float tmin = lim.t_min;
	const float fmax = lim.f_max;

	if (r0 <= mu * t0 && t0 >= tmin && r0 * r0 + t0 * t0 <= fmax * fmax) {
		r = r0;
		t = t0;
		return false;
	}

	float best_d2 = INFINITY;
	auto consider = [&](float rc, float tc) {
		const float d2 = (rc - r0) * (rc - r0) + (tc - t0) * (tc - t0);

		if (d2 < best_d2) {
			best_d2 = d2;
			r = rc;
			t = tc;
		}
	};

	const float inv_sqrt = 1.f / sqrtf(1.f + mu * mu);
	const float t_corner_cone = fmax * inv_sqrt;                       // cone edge meets the thrust cap
	const float r_floor_max = fminf(mu * tmin, sqrtf(fmaxf(fmax * fmax - tmin * tmin, 0.f)));

	// cone edge r = mu t, t in [tmin, t_corner_cone]
	if (t_corner_cone >= tmin) {
		float alpha = (mu * r0 + t0) / (1.f + mu * mu);
		alpha = fminf(fmaxf(alpha, tmin), t_corner_cone);
		consider(mu * alpha, alpha);
	}

	// floor t = tmin, r in [0, r_floor_max]
	consider(fminf(fmaxf(r0, 0.f), r_floor_max), tmin);

	// thrust cap r^2 + t^2 = fmax^2, between the top (0, fmax) and the lower corner of the arc
	{
		// lower end of the arc: where it meets the cone edge, or the floor if the floor is reached first
		float r_lo;
		float t_lo;

		if (t_corner_cone >= tmin) {
			r_lo = mu * t_corner_cone;
			t_lo = t_corner_cone;

		} else {
			r_lo = sqrtf(fmaxf(fmax * fmax - tmin * tmin, 0.f));
			t_lo = tmin;
		}

		const float n0 = sqrtf(r0 * r0 + t0 * t0);

		if (n0 > 1e-6f) {
			const float rc = fmax * r0 / n0;
			const float tc = fmax * t0 / n0;

			if (tc >= t_lo && rc <= r_lo + 1e-6f) {
				consider(rc, tc);

			} else {
				consider(r_lo, t_lo);
				consider(0.f, fmax);
			}

		} else {
			consider(r_lo, t_lo);
		}
	}

	return true;
}

// Project a total acceleration a (NED) onto C. Returns true if it moved.
inline bool project(const float a_in[3], float a_out[3], const Limits &lim)
{
	const float sx = a_in[0];
	const float sy = a_in[1];
	const float r0 = sqrtf(sx * sx + sy * sy);
	const float t0 = kGravity - a_in[2];
	float r = r0;
	float t = t0;
	const bool moved = projectRT(r0, t0, lim, r, t);

	if (!moved) {
		a_out[0] = a_in[0];
		a_out[1] = a_in[1];
		a_out[2] = a_in[2];
		return false;
	}

	if (r0 > 1e-6f) {
		a_out[0] = sx * (r / r0);
		a_out[1] = sy * (r / r0);

	} else {
		a_out[0] = r; // direction undefined; only reached with r = 0 (below the floor on the axis)
		a_out[1] = 0.f;
	}

	a_out[2] = kGravity - t;
	return true;
}

// Tilt [rad] and thrust magnitude [m/s^2] of a total acceleration.
inline void tiltAndThrust(const float a[3], float &tilt_rad, float &f)
{
	const float r = sqrtf(a[0] * a[0] + a[1] * a[1]);
	const float t = kGravity - a[2];
	tilt_rad = atan2f(r, t);
	f = sqrtf(r * r + t * t);
}

} // namespace thrust_cone
