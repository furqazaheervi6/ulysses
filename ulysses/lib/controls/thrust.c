#include <float.h>
#include <math.h>
#include <stddef.h>

#include "ulysses/lib/assert.h"
#include "ulysses/lib/controls/thrust.h"

/// How far the squared length of t_hat may be from 1 through rounding
#define THRUST_UNIT_TOLERANCE (1e-3f)

/// How far |t_perp|^2 may exceed |t|^2 through rounding, as a fraction of |t|^2
#define THRUST_ROUNDING_TOLERANCE (1e-5f)

static bool is_finite3(const float v[3])
{
    return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]);
}

static float dot3(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

bool thrust_desired_direction(const float tau_gim[3], const float r_gim[3], const float t[3],
                              float t_des_hat_out[3])
{
    ULYSSES_ASSERT(tau_gim != NULL && r_gim != NULL && t != NULL,
                   "Thrust direction inputs must be non NULL");
    ULYSSES_ASSERT(t_des_hat_out != NULL, "Thrust direction output must be non NULL");
    ULYSSES_ASSERT(is_finite3(tau_gim), "Gimbal torque must be finite");
    ULYSSES_ASSERT(is_finite3(r_gim), "Gimbal vector must be finite");
    ULYSSES_ASSERT(is_finite3(t), "Thrust must be finite");

    float r_sq = dot3(r_gim, r_gim);
    ULYSSES_ASSERT(r_sq > FLT_MIN && isfinite(r_sq), "Gimbal vector must be non zero");

    float t_sq = dot3(t, t);
    ULYSSES_ASSERT(isfinite(t_sq), "Thrust is too large");
    if (!(t_sq > FLT_MIN)) {
        return false;
    }

    float perp[3] = {
        (tau_gim[1] * r_gim[2] - tau_gim[2] * r_gim[1]) / r_sq,
        (tau_gim[2] * r_gim[0] - tau_gim[0] * r_gim[2]) / r_sq,
        (tau_gim[0] * r_gim[1] - tau_gim[1] * r_gim[0]) / r_sq,
    };

    float perp_sq = dot3(perp, perp);
    // Written so that an overflow to infinity or NaN also returns false
    if (!(perp_sq <= t_sq * (1.0f + THRUST_ROUNDING_TOLERANCE))) {
        return false;
    }

    float par = sqrtf(fmaxf(t_sq - perp_sq, 0.0f));
    float r_length = sqrtf(r_sq);

    // Computed before writing, so the output may be the same array as an input
    float des[3];
    for (int i = 0; i < 3; i++) {
        des[i] = perp[i] + par * (r_gim[i] / r_length);
    }

    float des_length = sqrtf(dot3(des, des));
    for (int i = 0; i < 3; i++) {
        t_des_hat_out[i] = des[i] / des_length;
    }

    return true;
}

float thrust_magnitude(float mass_kg, const float accel[3], const float t_hat[3])
{
    ULYSSES_ASSERT(accel != NULL && t_hat != NULL, "Thrust magnitude inputs must be non NULL");
    ULYSSES_ASSERT(isfinite(mass_kg) && mass_kg > 0.0f, "Mass must be finite and positive");
    ULYSSES_ASSERT(is_finite3(accel), "Acceleration must be finite");
    // Written so NaN also fails
    ULYSSES_ASSERT(fabsf(dot3(t_hat, t_hat) - 1.0f) <= THRUST_UNIT_TOLERANCE,
                   "Thrust direction must be a unit vector");

    return mass_kg * dot3(accel, t_hat);
}
