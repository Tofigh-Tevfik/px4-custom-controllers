// flatness_rate_reference.hpp
// Differential-flatness helpers shared by the MPC and CMPC position controllers: the rotation-rate reference of the
// desired thrust direction, which the attitude MPC uses as its rate reference (MPC_ATT_RREF_EN).

#pragma once

#include <uORB/topics/multi_trajectory_setpoint.h>
#include <px4_platform_common/defines.h>
#include <lib/mathlib/mathlib.h>
#include <matrix/matrix/math.hpp>

#include <cstdint>
#include <cstring>

namespace flatness
{

static constexpr float kRefSampleDt = 0.01f; // trajectory samples are 10 ms apart
static constexpr float kRateRefMax = 3.f;    // [rad/s]; the reference is below 2.4 rad/s inside id_35

// Reference jerk at sample 0 of the reference horizon.
// centred = true: least-squares slope of the reference acceleration over samples -2..+2 (5 points, zero phase),
// (-2 a[-2] - a[-1] + a[1] + 2 a[2]) / (10 dt). Samples -1 and -2 are remembered from earlier messages; how far the
// trajectory advanced between two messages is found by matching the new samples against the previous ones (in
// trajectory playback the samples are the file values, so they match exactly).
// Otherwise, or while the past samples are unknown: forward difference (a[1] - a[0]) / dt.
class ReferenceJerk
{
public:
	bool update(const multi_trajectory_setpoint_s &multi_ref, const matrix::Vector3f &a0, bool centred, matrix::Vector3f &jerk)
	{
		matrix::Vector3f cur[kKeep];
		int n = 0;

		for (; n < kKeep && n < multi_ref.horizon_length; n++) {
			if (!PX4_ISFINITE(multi_ref.accel_x[n]) || !PX4_ISFINITE(multi_ref.accel_y[n]) || !PX4_ISFINITE(multi_ref.accel_z[n])) {
				break;
			}

			cur[n] = matrix::Vector3f(multi_ref.accel_x[n], multi_ref.accel_y[n], multi_ref.accel_z[n]);
		}

		updatePast(cur, n);

		for (int i = 0; i < n; i++) {
			_prev[i] = cur[i];
		}

		_prev_n = n;

		if (n < 2) {
			return false;
		}

		if (centred && _past_n == 2 && n >= 3) {
			jerk = (-2.f * _past[1] - _past[0] + cur[1] + 2.f * cur[2]) / (10.f * kRefSampleDt);

		} else {
			jerk = (cur[1] - a0) / kRefSampleDt;
		}

		return true;
	}

private:
	static constexpr int kKeep = 5; // samples 0..4 of the previous message

	// exact (bitwise) equality: the samples of consecutive messages are the same file values
	static bool bitsEqual(float x, float y)
	{
		uint32_t ux;
		uint32_t uy;
		memcpy(&ux, &x, sizeof(ux));
		memcpy(&uy, &y, sizeof(uy));
		return ux == uy;
	}

	static bool same(const matrix::Vector3f &a, const matrix::Vector3f &b)
	{
		return bitsEqual(a(0), b(0)) && bitsEqual(a(1), b(1)) && bitsEqual(a(2), b(2));
	}

	void updatePast(const matrix::Vector3f *cur, int n)
	{
		int shift = -1;

		for (int s = 0; s < _prev_n && n >= 2; s++) {
			if (same(cur[0], _prev[s]) && (s + 1 >= _prev_n || same(cur[1], _prev[s + 1]))) {
				shift = s;
				break;
			}
		}

		if (shift < 0) {
			_past_n = 0; // unknown history: fall back to the forward difference until it is rebuilt

		} else if (shift == 1) {
			_past[1] = _past[0];
			_past[0] = _prev[0];
			_past_n = math::min(_past_n + 1, 2);

		} else if (shift >= 2) {
			_past[0] = _prev[shift - 1];
			_past[1] = _prev[shift - 2];
			_past_n = 2;
		}
	}

	matrix::Vector3f _prev[kKeep] {};
	int _prev_n{0};
	matrix::Vector3f _past[2] {}; // samples -1 and -2 of the current message
	int _past_n{0};
};

// Rotation-rate reference of the desired thrust direction (NED, thrust along -z_b):
// z_b = -T_vec/|T| turns with dz_b/dt = -(j - (j.z_b) z_b) / |T|; the minimal rotation doing that is
// Omega = z_b x dz_b/dt (world frame, perpendicular to z_b). In a body frame with this z axis its x/y components are the
// flatness body rates (w_x = h.y_b, w_y = -h.x_b). It is kept in the world frame so the attitude MPC can express it in the
// vehicle's actual body frame (the actual yaw can differ from the desired one by tens of degrees).
// z_b_des and T_mag are the desired body z axis and thrust acceleration after saturation. Tilt braking: the part of the
// rotation that increases the tilt is scaled from full strength at (max_tilt - brake_margin) down to zero at max_tilt, and
// is zero while the thrust vector is tilt-limited (brake_margin <= 0: only the tilt-limited case). |Omega| <= kRateRefMax.
inline bool thrustDirectionRate(const matrix::Vector3f &jerk, const matrix::Vector3f &z_b_des, float T_mag, bool tilt_limited,
				float max_tilt_rad, float brake_margin_rad, matrix::Vector3f &rate_ref)
{
	if (!PX4_ISFINITE(jerk(0)) || !PX4_ISFINITE(jerk(1)) || !PX4_ISFINITE(jerk(2))) {
		return false;
	}

	matrix::Vector3f z_b_dot = -(jerk - jerk.dot(z_b_des) * z_b_des) / T_mag;

	float keep = 1.f; // fraction of the tilt-increasing rotation that is kept

	if (tilt_limited) {
		keep = 0.f;

	} else if (brake_margin_rad > 0.f) {
		const float tilt = acosf(math::constrain(z_b_des(2), -1.f, 1.f));
		keep = math::constrain((max_tilt_rad - tilt) / brake_margin_rad, 0.f, 1.f);
	}

	if (keep < 1.f) {
		const matrix::Vector3f e_z(0.f, 0.f, 1.f);
		matrix::Vector3f towards_level = e_z - e_z.dot(z_b_des) * z_b_des;

		if (towards_level.norm_squared() > 1e-6f) {
			towards_level.normalize();
			const float tilt_rate = z_b_dot.dot(towards_level); // < 0: tilting further

			if (tilt_rate < 0.f) {
				z_b_dot -= (1.f - keep) * tilt_rate * towards_level;
			}
		}
	}

	rate_ref = z_b_des.cross(z_b_dot);
	const float rate_ref_norm = rate_ref.norm();

	if (rate_ref_norm > kRateRefMax) {
		rate_ref *= kRateRefMax / rate_ref_norm;
	}

	return true;
}

} // namespace flatness
