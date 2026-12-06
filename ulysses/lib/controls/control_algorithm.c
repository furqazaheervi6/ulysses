#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>

#include "ulysses/lib/assert.h"
#include "ulysses/lib/controls/control_algorithm.h"

/// MATLAB eps, the spacing of doubles at 1
#define CA_EPS (2.220446049250313e-16f)

static float clampf(float x, float lo, float hi)
{
    return fminf(fmaxf(x, lo), hi);
}

static bool is_finite3(const float v[3])
{
    return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]);
}

static bool is_finite_quat(quaternion_t q)
{
    return isfinite(q.q[0]) && isfinite(q.q[1]) && isfinite(q.q[2]) && isfinite(q.q[3]);
}

static bool is_finite_params(const ca_params_t *p)
{
    bool ok = is_finite3(p->torque_kp) && is_finite3(p->torque_ki) && is_finite3(p->torque_kd) &&
              is_finite3(p->inertia[0]) && is_finite3(p->inertia[1]) && is_finite3(p->inertia[2]);
    return ok && isfinite(p->lever_arm_m) && isfinite(p->mass_kg) && isfinite(p->thrust_kp) &&
           isfinite(p->thrust_ki) && isfinite(p->thrust_kd);
}

/// MATLAB safe_denom: x itself, unless |x| < eps, then eps with the sign of x (+eps for zero)
static float safe_denom(float x)
{
    float magnitude = fmaxf(fabsf(x), CA_EPS);
    float sign = (x > 0.0f) ? 1.0f : ((x < 0.0f) ? -1.0f : 0.0f);
    float zero = (x == 0.0f) ? 1.0f : 0.0f;
    return magnitude * (sign + zero);
}

/// axis_error: twice the vector part of conj(q) * q_des, with a non-negative scalar part
static void axis_error(quaternion_t q, quaternion_t q_des, float phi_out[3])
{
    quaternion_t q_err = quaternion_multiply(quaternion_conjugate(q), q_des);
    float sign = (q_err.w >= 0.0f) ? 1.0f : -1.0f;
    for (int i = 0; i < 3; i++) {
        phi_out[i] = sign * 2.0f * q_err.v[i];
    }
}

/// torque_ctrl: tau_cmd = -Kp .* phi - Ki .* integral(phi) - Kd .* omega + omega x (I * omega)
static void torque_ctrl(ca_state_t *state, quaternion_t q, quaternion_t q_des, const float w[3],
                        const ca_params_t *params, float dt_s, float tau_cmd_out[3])
{
    float phi[3];
    axis_error(q, q_des, phi);

    float iw[3];
    for (int i = 0; i < 3; i++) {
        iw[i] = params->inertia[i][0] * w[0] + params->inertia[i][1] * w[1] +
                params->inertia[i][2] * w[2];
    }
    float gyro[3] = {
        w[1] * iw[2] - w[2] * iw[1],
        w[2] * iw[0] - w[0] * iw[2],
        w[0] * iw[1] - w[1] * iw[0],
    };

    for (int i = 0; i < 3; i++) {
        // The integral term is not in the MATLAB and is off while torque_ki is 0. The integrator
        // is then kept at 0, so switching the term on later does not start from stale windup.
        if (params->torque_ki[i] == 0.0f) {
            state->phi_integral[i] = 0.0f;
        } else {
            state->phi_integral[i] = clampf(state->phi_integral[i] + phi[i] * dt_s,
                                            -CA_TORQUE_INTEGRAL_MAX, CA_TORQUE_INTEGRAL_MAX);
        }

        float tau_pd = -params->torque_kp[i] * phi[i] -
                       params->torque_ki[i] * state->phi_integral[i] - params->torque_kd[i] * w[i];
        tau_cmd_out[i] = tau_pd + gyro[i];
    }
}

/// torque_decomp
static void torque_decomp(const float tau_cmd[3], const float thrust_dir[3], float *tau_thr_mag_out,
                          float tau_gim_out[3])
{
    float a = safe_denom(thrust_dir[2]);
    float mag = clampf(tau_cmd[2] / a, -CA_TAU_THR_MAX_NM, CA_TAU_THR_MAX_NM);
    *tau_thr_mag_out = mag;
    for (int i = 0; i < 3; i++) {
        tau_gim_out[i] = tau_cmd[i] - mag * thrust_dir[i];
    }
}

/// gimbal_ctrl, with t_dir written to state->t_prev by the caller
static void gimbal_ctrl(const float tau_gim[3], float lever_arm, float thrust, float t_dir_out[3],
                        float *servo_x_deg, float *servo_y_deg)
{
    float b = safe_denom(lever_arm * thrust);
    float tx = clampf(-tau_gim[0] / b, -CA_GIMBAL_LIMIT_RAD, CA_GIMBAL_LIMIT_RAD);
    float ty = clampf(-tau_gim[1] / b, -CA_GIMBAL_LIMIT_RAD, CA_GIMBAL_LIMIT_RAD);

    const float rad_to_deg = 57.29577951308232f;
    *servo_x_deg = tx * rad_to_deg;
    *servo_y_deg = ty * rad_to_deg;

    // get_thrust_dir. The thrust axis is +z (the MATLAB has -z). The tilt signs are the MATLAB's:
    // a positive tx tilts the thrust toward +y and a positive ty toward -x.
    t_dir_out[0] = -sinf(ty);
    t_dir_out[1] = sinf(tx) * cosf(ty);
    t_dir_out[2] = cosf(tx) * cosf(ty);
}

/// thrust_ctrl, with gimbal_thrust_from_vertical folded in
static float thrust_ctrl(ca_state_t *state, const ca_params_t *params, quaternion_t q, float z_pos,
                         float z_pos_des, float dt_s)
{
    float z_err = z_pos_des - z_pos;
    state->z_integral += z_err * dt_s;
    float deriv = (z_err - state->z_prev_err) / dt_s;
    state->z_prev_err = z_err;
    float a_z = params->thrust_kp * z_err + params->thrust_ki * state->z_integral +
                params->thrust_kd * deriv;

    float t_z = params->mass_kg * (CA_GRAVITY_M_S2 + a_z);

    // gimbal_thrust_from_vertical: qx = q(2), qy = q(3)
    float qx = q.v[0];
    float qy = q.v[1];
    float cos_tilt = 1.0f - 2.0f * (qx * qx + qy * qy);
    float cos_eff = fmaxf(cos_tilt, CA_COS_TILT_MIN);

    return clampf(t_z / cos_eff, CA_THRUST_MIN_N, CA_THRUST_MAX_N);
}

void control_algorithm_init(ca_state_t *state)
{
    ULYSSES_ASSERT(state != NULL, "Control algorithm state must be non NULL");
    state->t_prev[0] = 0.0f;
    state->t_prev[1] = 0.0f;
    state->t_prev[2] = 1.0f;
    for (int i = 0; i < 3; i++) {
        state->phi_integral[i] = 0.0f;
    }
    state->z_integral = 0.0f;
    state->z_prev_err = 0.0f;
}

void control_algorithm_step(ca_state_t *state, const ca_params_t *params, quaternion_t q,
                            quaternion_t q_des, const float omega[3], float z_pos, float z_pos_des,
                            float dt_s, ca_output_t *out)
{
    ULYSSES_ASSERT(state != NULL && params != NULL && omega != NULL && out != NULL,
                   "Control algorithm arguments must be non NULL");
    ULYSSES_ASSERT(is_finite_quat(q) && is_finite_quat(q_des), "Quaternions must be finite");
    // Written so NaN also fails
    ULYSSES_ASSERT(quaternion_norm(q) > FLT_MIN && quaternion_norm(q_des) > FLT_MIN,
                   "Quaternions must be non-zero");
    // A NaN here would not fail later: fminf and fmaxf drop it, and the clamps return a limit
    ULYSSES_ASSERT(is_finite_params(params), "Parameters must be finite");
    ULYSSES_ASSERT(params->mass_kg > 0.0f, "Mass must be positive");
    ULYSSES_ASSERT(is_finite3(omega) && isfinite(z_pos) && isfinite(z_pos_des),
                   "Angular velocity and z position must be finite");
    // Written so NaN also fails
    ULYSSES_ASSERT(dt_s > 0.0f && isfinite(dt_s), "Time step must be positive and finite");

    float tau_cmd[3];
    torque_ctrl(state, q, q_des, omega, params, dt_s, tau_cmd);

    float tau_gim[3];
    float tau_thr_mag;
    torque_decomp(tau_cmd, state->t_prev, &tau_thr_mag, tau_gim);

    float thrust = thrust_ctrl(state, params, q, z_pos, z_pos_des, dt_s);

    float servo_x_deg;
    float servo_y_deg;
    gimbal_ctrl(tau_gim, params->lever_arm_m, thrust, state->t_prev, &servo_x_deg, &servo_y_deg);

    out->tau_thr_mag = tau_thr_mag;
    out->thrust = thrust;
    out->servo_x_deg = servo_x_deg;
    out->servo_y_deg = servo_y_deg;
}
