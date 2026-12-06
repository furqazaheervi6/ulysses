#include <math.h>
#include <stddef.h>

#include "ulysses/lib/assert.h"
#include "ulysses/lib/controls/tvc.h"

/// The MATLAB eps, 2^-52, as the smallest divisor magnitude
#define TVC_SAFE_DENOM_EPS (2.220446049250313e-16f)

/// The tilt cosine is floored here so the thrust request stays bounded
#define TVC_COS_TILT_MIN (0.1f)

static bool is_finite3(const float v[3])
{
    return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]);
}

static bool is_finite_quaternion(quaternion_t q)
{
    return isfinite(q.q[0]) && isfinite(q.q[1]) && isfinite(q.q[2]) && isfinite(q.q[3]);
}

static float clamp_symmetric(float value, float limit)
{
    return fminf(fmaxf(value, -limit), limit);
}

float tvc_safe_denom(float x)
{
    ULYSSES_ASSERT(isfinite(x), "Divisor must be finite");

    float magnitude = fmaxf(fabsf(x), TVC_SAFE_DENOM_EPS);

    // Zero takes the positive sign, as in the MATLAB
    return (x < 0.0f) ? -magnitude : magnitude;
}

void tvc_thrust_direction(float tx_rad, float ty_rad, float t_hat_out[3])
{
    ULYSSES_ASSERT(t_hat_out != NULL, "Thrust direction output must be non NULL");
    ULYSSES_ASSERT(isfinite(tx_rad) && isfinite(ty_rad), "Gimbal angles must be finite");

    t_hat_out[0] = -sinf(ty_rad);
    t_hat_out[1] = sinf(tx_rad) * cosf(ty_rad);
    t_hat_out[2] = -cosf(tx_rad) * cosf(ty_rad);
}

void tvc_axis_error(quaternion_t q, quaternion_t q_des, float axis_err_out[3])
{
    ULYSSES_ASSERT(axis_err_out != NULL, "Attitude error output must be non NULL");
    ULYSSES_ASSERT(is_finite_quaternion(q) && is_finite_quaternion(q_des),
                   "Quaternions must be finite");

    quaternion_t q_err =
        quaternion_shortest_path(quaternion_multiply(quaternion_conjugate(q), q_des));

    for (int i = 0; i < 3; i++) {
        axis_err_out[i] = 2.0f * q_err.v[i];
    }
}

void tvc_inertial_torque(const float axis_err[3], const float omega[3],
                         const tvc_torque_gains_t *gains, float tau_pd_out[3])
{
    ULYSSES_ASSERT(axis_err != NULL && omega != NULL, "PD torque inputs must be non NULL");
    ULYSSES_ASSERT(gains != NULL && tau_pd_out != NULL,
                   "PD torque gains and output must be non NULL");
    ULYSSES_ASSERT(is_finite3(axis_err) && is_finite3(omega), "PD torque inputs must be finite");
    ULYSSES_ASSERT(is_finite3(gains->kp) && is_finite3(gains->kd), "PD gains must be finite");

    for (int i = 0; i < 3; i++) {
        tau_pd_out[i] = -gains->kp[i] * axis_err[i] - gains->kd[i] * omega[i];
    }
}

void tvc_torque_ctrl(quaternion_t q, quaternion_t q_des, const float omega[3],
                     const fc_vehicle_properties_t *vehicle, const tvc_torque_gains_t *gains,
                     float tau_cmd_out[3], float tau_pd_out[3])
{
    ULYSSES_ASSERT(omega != NULL && vehicle != NULL, "Torque inputs must be non NULL");
    ULYSSES_ASSERT(tau_cmd_out != NULL, "Torque command output must be non NULL");
    const float (*inertia)[3] = vehicle->inertia_kg_m2;
    ULYSSES_ASSERT(is_finite3(inertia[0]) && is_finite3(inertia[1]) && is_finite3(inertia[2]),
                   "Inertia must be finite");

    float axis_err[3];
    float tau_pd[3];
    tvc_axis_error(q, q_des, axis_err);
    tvc_inertial_torque(axis_err, omega, gains, tau_pd);

    // omega x (I * omega)
    float h[3];
    for (int i = 0; i < 3; i++) {
        h[i] = inertia[i][0] * omega[0] + inertia[i][1] * omega[1] + inertia[i][2] * omega[2];
    }
    float gyro[3] = {
        omega[1] * h[2] - omega[2] * h[1],
        omega[2] * h[0] - omega[0] * h[2],
        omega[0] * h[1] - omega[1] * h[0],
    };

    for (int i = 0; i < 3; i++) {
        tau_cmd_out[i] = tau_pd[i] + gyro[i];
    }
    if (tau_pd_out != NULL) {
        for (int i = 0; i < 3; i++) {
            tau_pd_out[i] = tau_pd[i];
        }
    }
}

void tvc_torque_decomp(const float tau_cmd[3], const float t_hat[3], float tau_thr_max,
                       float *tau_thr_mag_out, float tau_gim_out[3])
{
    ULYSSES_ASSERT(tau_cmd != NULL && t_hat != NULL, "Torque split inputs must be non NULL");
    ULYSSES_ASSERT(tau_thr_mag_out != NULL && tau_gim_out != NULL,
                   "Torque split outputs must be non NULL");
    ULYSSES_ASSERT(is_finite3(tau_cmd) && is_finite3(t_hat), "Torque split inputs must be finite");
    // Written so NaN also fails
    ULYSSES_ASSERT(tau_thr_max >= 0.0f && isfinite(tau_thr_max),
                   "Roll torque limit must be finite and non-negative");

    float tau_thr_mag = clamp_symmetric(tau_cmd[2] / tvc_safe_denom(t_hat[2]), tau_thr_max);

    for (int i = 0; i < 3; i++) {
        tau_gim_out[i] = tau_cmd[i] - tau_thr_mag * t_hat[i];
    }
    *tau_thr_mag_out = tau_thr_mag;
}

void tvc_gimbal_ctrl(const float tau_gim[3], float lever_arm_m, float thrust_n, float max_x_rad,
                     float max_y_rad, float *theta_x_rad_out, float *theta_y_rad_out,
                     float t_hat_out[3])
{
    ULYSSES_ASSERT(tau_gim != NULL, "Gimbal torque must be non NULL");
    ULYSSES_ASSERT(theta_x_rad_out != NULL && theta_y_rad_out != NULL && t_hat_out != NULL,
                   "Gimbal outputs must be non NULL");
    ULYSSES_ASSERT(is_finite3(tau_gim), "Gimbal torque must be finite");
    ULYSSES_ASSERT(isfinite(lever_arm_m) && isfinite(thrust_n),
                   "Lever arm and thrust must be finite");
    // Written so NaN also fails
    ULYSSES_ASSERT(max_x_rad >= 0.0f && isfinite(max_x_rad) && max_y_rad >= 0.0f &&
                       isfinite(max_y_rad),
                   "Gimbal limits must be finite and non-negative");

    float b = tvc_safe_denom(lever_arm_m * thrust_n);
    float tx = clamp_symmetric(-tau_gim[0] / b, max_x_rad);
    float ty = clamp_symmetric(-tau_gim[1] / b, max_y_rad);

    *theta_x_rad_out = tx;
    *theta_y_rad_out = ty;
    tvc_thrust_direction(tx, ty, t_hat_out);
}

float tvc_gimbal_thrust_from_vertical(float tz_req_n, quaternion_t q)
{
    ULYSSES_ASSERT(isfinite(tz_req_n), "Requested thrust must be finite");
    ULYSSES_ASSERT(is_finite_quaternion(q), "Quaternion must be finite");

    float qx = q.v[0];
    float qy = q.v[1];
    float cos_tilt = 1.0f - 2.0f * (qx * qx + qy * qy);

    return tz_req_n / fmaxf(cos_tilt, TVC_COS_TILT_MIN);
}

void tvc_thrust_reset(tvc_thrust_state_t *state)
{
    ULYSSES_ASSERT(state != NULL, "Thrust state must be non NULL");

    pid_reset(&state->pid);
    state->prev_err = 0.0f;
    state->has_prev = false;
}

float tvc_thrust_ctrl(tvc_thrust_state_t *state, const tvc_thrust_config_t *config, float z_pos,
                      float z_pos_des, quaternion_t q, float dt_s, float *t_z_out,
                      float *z_pos_err_out)
{
    ULYSSES_ASSERT(state != NULL && config != NULL, "Thrust state and config must be non NULL");
    // Written so NaN also fails
    ULYSSES_ASSERT(dt_s > 0.0f && isfinite(dt_s), "Time step must be positive and finite");
    ULYSSES_ASSERT(isfinite(config->mass_kg) && config->mass_kg > 0.0f, "Mass must be positive");
    ULYSSES_ASSERT(isfinite(config->gravity_m_s2) && config->gravity_m_s2 > 0.0f,
                   "Gravity must be positive");
    ULYSSES_ASSERT(isfinite(config->kp) && isfinite(config->ki) && isfinite(config->kd),
                   "Thrust gains must be finite");
    ULYSSES_ASSERT(config->integral_limit >= 0.0f, "Integral limit must be non-negative");
    ULYSSES_ASSERT(isfinite(config->thrust_min_n) && isfinite(config->thrust_max_n) &&
                       config->thrust_min_n <= config->thrust_max_n,
                   "Thrust limits must be finite and ordered");
    ULYSSES_ASSERT(isfinite(z_pos) && isfinite(z_pos_des), "Positions must be finite");

    float err = z_pos_des - z_pos;
    float deriv = state->has_prev ? (err - state->prev_err) / dt_s : 0.0f;
    state->prev_err = err;
    state->has_prev = true;

    float a_z = pid_step(&state->pid, config->kp, config->ki, config->kd, config->integral_limit,
                         err, deriv, dt_s);

    float t_z = config->mass_kg * (config->gravity_m_s2 + a_z);
    float thrust = tvc_gimbal_thrust_from_vertical(t_z, q);

    if (t_z_out != NULL) {
        *t_z_out = t_z;
    }
    if (z_pos_err_out != NULL) {
        *z_pos_err_out = err;
    }

    return fminf(fmaxf(thrust, config->thrust_min_n), config->thrust_max_n);
}
