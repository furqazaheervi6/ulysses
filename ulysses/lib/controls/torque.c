#include <math.h>
#include <stdbool.h>
#include <stddef.h>

#include "ulysses/lib/assert.h"
#include "ulysses/lib/controls/torque.h"

/// How far the squared length of t_hat may be from 1 through rounding
#define TORQUE_UNIT_TOLERANCE (1e-3f)

static bool is_finite3(const float v[3])
{
    return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]);
}

void torque_attitude_error(quaternion_t q_des, quaternion_t q_meas, float phi_out[3])
{
    ULYSSES_ASSERT(phi_out != NULL, "Attitude error output must be non NULL");

    // World-frame error: the correction left-multiplies, q_des = q_err * q_meas
    quaternion_t q_err = quaternion_multiply(q_des, quaternion_conjugate(q_meas));

    // Also rejects a zero or non-finite q_des or q_meas, and takes the shortest way round
    quaternion_to_rotation_vector(q_err, phi_out);
}

void torque_gyroscopic(const fc_vehicle_properties_t *vehicle, const float omega[3],
                       float tau_gyro_out[3])
{
    ULYSSES_ASSERT(vehicle != NULL && omega != NULL, "Gyro term inputs must be non NULL");
    ULYSSES_ASSERT(tau_gyro_out != NULL, "Gyro term output must be non NULL");
    const float (*inertia)[3] = vehicle->inertia_kg_m2;
    ULYSSES_ASSERT(is_finite3(inertia[0]) && is_finite3(inertia[1]) && is_finite3(inertia[2]),
                   "Inertia must be finite");
    ULYSSES_ASSERT(is_finite3(omega), "Angular velocity must be finite");

    // Copied so the output may be the same array as omega
    float w[3] = {omega[0], omega[1], omega[2]};
    float h[3];
    for (int i = 0; i < 3; i++) {
        h[i] = inertia[i][0] * w[0] + inertia[i][1] * w[1] + inertia[i][2] * w[2];
    }

    // h x omega, the order of the docs, see torque.h
    tau_gyro_out[0] = h[1] * w[2] - h[2] * w[1];
    tau_gyro_out[1] = h[2] * w[0] - h[0] * w[2];
    tau_gyro_out[2] = h[0] * w[1] - h[1] * w[0];
}

void torque_command(quaternion_t q_des, quaternion_t q_meas, const fc_vehicle_properties_t *vehicle,
                    const float omega[3], float tau_cmd_out[3])
{
    ULYSSES_ASSERT(tau_cmd_out != NULL, "Torque command output must be non NULL");

    float phi[3];
    float tau_gyro[3];
    torque_attitude_error(q_des, q_meas, phi);
    torque_gyroscopic(vehicle, omega, tau_gyro);

    for (int i = 0; i < 3; i++) {
        tau_cmd_out[i] = tau_gyro[i] + phi[i];
    }
}

void torque_split(const float tau_cmd[3], const float t_hat[3], float tau_roll_out[3],
                  float tau_gim_out[3])
{
    ULYSSES_ASSERT(tau_cmd != NULL && t_hat != NULL, "Torque split inputs must be non NULL");
    ULYSSES_ASSERT(tau_roll_out != NULL && tau_gim_out != NULL,
                   "Torque split outputs must be non NULL");
    ULYSSES_ASSERT(tau_roll_out != tau_gim_out, "Torque split outputs must be separate arrays");
    ULYSSES_ASSERT(is_finite3(tau_cmd), "Torque command must be finite");

    float length_sq = t_hat[0] * t_hat[0] + t_hat[1] * t_hat[1] + t_hat[2] * t_hat[2];
    // Written so NaN also fails
    ULYSSES_ASSERT(fabsf(length_sq - 1.0f) <= TORQUE_UNIT_TOLERANCE,
                   "Thrust direction must be a unit vector");

    float along = tau_cmd[0] * t_hat[0] + tau_cmd[1] * t_hat[1] + tau_cmd[2] * t_hat[2];

    // Computed before writing, so an output may be the same array as an input
    float roll[3];
    float gim[3];
    for (int i = 0; i < 3; i++) {
        roll[i] = along * t_hat[i];
        gim[i] = tau_cmd[i] - roll[i];
    }
    for (int i = 0; i < 3; i++) {
        tau_roll_out[i] = roll[i];
        tau_gim_out[i] = gim[i];
    }
}
