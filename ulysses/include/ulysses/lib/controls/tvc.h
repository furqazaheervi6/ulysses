#ifndef ULYSSES_LIB_CONTROLS_TVC
#define ULYSSES_LIB_CONTROLS_TVC

#include <stdbool.h>

#include "ulysses/lib/controls/flight_config.h"
#include "ulysses/lib/controls/pid.h"

#include "ulysses/lib/math/quaternion.h"

/**
 * @file
 * Thrust vector control: attitude torque, torque split, gimbal angles and thrust magnitude
 *
 * A port of the MATLAB controller (torque_ctrl, torque_decomp, gimbal_ctrl, thrust_ctrl). The
 * signal path, one step:
 *
 *   q, q_des, omega --tvc_torque_ctrl()--> tau_cmd
 *   tau_cmd, t_hat  --tvc_torque_decomp()--> tau_gim (and a roll term, tau_thr_mag)
 *   tau_gim, L, T   --tvc_gimbal_ctrl()--> theta_x, theta_y, t_hat (for the next step)
 *   z, z_des, q     --tvc_thrust_ctrl()--> T
 *
 * This module is independent of torque.h, gimbal.h and thrust.h, which follow the docs page and
 * use different conventions. Do not mix the two sets in one control law.
 *
 * Conventions of this module, taken from the MATLAB:
 *  - Quaternions are Hamilton, scalar-first, as in quaternion.h.
 *  - The attitude error is q_err = conj(q_meas) * q_des. By the rule in flight_controller.h this
 *    is a rotation in the BODY frame, so omega, the inertia, tau_cmd and t_hat are all body-frame
 *    vectors. The docs page uses q_des * conj(q_meas), a world-frame error. They are not the same.
 *  - The thrust points along -z at zero gimbal angle: t_hat = [-sin(ty), sin(tx) cos(ty),
 *    -cos(tx) cos(ty)]. gimbal.h has the thrust along +z. A positive theta_x tilts the thrust
 *    toward +y and a positive theta_y toward -x.
 *  - Angles are in radians. The MATLAB reports the servo angles in degrees; convert at the
 *    servo driver.
 *  - Vectors are indexed (x, y, z).
 *
 * Open points, ported as written and to be confirmed with the controls team:
 *  - The attitude loop is tau_pd = -Kp * axis_err - Kd * omega. axis_err is the rotation that
 *    takes q to q_des, so a positive Kp pushes AWAY from q_des. The gains must be negative for
 *    the loop to be stable, or the sign is a bug in the MATLAB. Check this in simulation first.
 *  - axis_err is 2 * the vector part of q_err, which is the rotation angle only for small angles
 *    (it is 2 * sin(angle / 2)). It is not the rotation vector of quaternion_to_rotation_vector().
 *  - tau_thr_mag is the z torque divided by the z component of t_hat. It is a torque ratio, and
 *    the MATLAB limits it to +/-45 with no units given.
 *  - The gimbal angle is the torque divided by L * T, a small-angle linearisation of
 *    tau = L * T * sin(theta). It is only valid while theta stays well under 1 rad.
 */

/** @brief Per-axis proportional and derivative gains of the attitude loop */
typedef struct tvc_torque_gains {
    float kp[3]; ///< Multiplies axis_err, per axis
    float kd[3]; ///< Multiplies omega, per axis
} tvc_torque_gains_t;

/** @brief Parameters of the vertical thrust loop */
typedef struct tvc_thrust_config {
    float mass_kg;        ///< Vehicle mass, finite and positive
    float gravity_m_s2;   ///< Gravity magnitude, finite and positive (the MATLAB uses 9.8067)
    float kp;             ///< Proportional gain on the z position error, in m/s^2 per metre
    float ki;             ///< Integral gain
    float kd;             ///< Derivative gain
    float integral_limit; ///< Largest magnitude of the integrator, in metre seconds. Use FLT_MAX
                          ///< for no anti-windup, as the MATLAB has none.
    float thrust_min_n;   ///< Lower thrust limit (the MATLAB uses 1)
    float thrust_max_n;   ///< Upper thrust limit (the MATLAB uses 20), at least thrust_min_n
} tvc_thrust_config_t;

/**
 * @brief State of the vertical thrust loop, replacing the MATLAB persistent variables
 *
 * Zero it with tvc_thrust_reset() before the first call.
 */
typedef struct tvc_thrust_state {
    pid_state_t pid;
    float prev_err;
    bool has_prev; ///< False until the first step, which skips the derivative
} tvc_thrust_state_t;

/**
 * @brief Returns x with its magnitude raised to at least 2^-52, keeping its sign (+ for zero)
 *
 * The MATLAB safe_denom: a divisor that is never zero. The floor is the double eps of the MATLAB,
 * not FLT_EPSILON, so the result of a division by it can be large; the callers clamp it.
 *
 * @param x Finite value
 */
float tvc_safe_denom(float x);

/**
 * @brief Returns the thrust direction for a pair of gimbal angles
 *
 * t_hat = [-sin(ty), sin(tx) cos(ty), -cos(tx) cos(ty)], a unit vector.
 *
 * @param tx_rad Finite gimbal angle about x
 * @param ty_rad Finite gimbal angle about y
 * @param[out] t_hat_out Non-NULL thrust direction
 */
void tvc_thrust_direction(float tx_rad, float ty_rad, float t_hat_out[3]);

/**
 * @brief Returns the attitude error as 2 * the vector part of conj(q) * q_des
 *
 * The sign is chosen so the error comes from the shortest rotation: q_err is flipped when its
 * scalar part is negative. Zero when q equals q_des.
 *
 * @param q Measured orientation, finite
 * @param q_des Desired orientation, finite
 * @param[out] axis_err_out Non-NULL error vector, in the body frame
 */
void tvc_axis_error(quaternion_t q, quaternion_t q_des, float axis_err_out[3]);

/**
 * @brief Returns the PD torque -kp .* axis_err - kd .* omega, element by element
 *
 * @param axis_err Non-NULL finite attitude error
 * @param omega Non-NULL finite angular velocity in radians per second
 * @param gains Non-NULL finite gains
 * @param[out] tau_pd_out Non-NULL torque; may be the same array as axis_err or omega
 */
void tvc_inertial_torque(const float axis_err[3], const float omega[3],
                         const tvc_torque_gains_t *gains, float tau_pd_out[3]);

/**
 * @brief Returns the torque command tau_pd + omega x (I * omega)
 *
 * The gyroscopic term is cross(omega, I * omega), which cancels it correctly in Euler's equation.
 * (torque.h has the operands the other way round.)
 *
 * @param q Measured orientation, finite
 * @param q_des Desired orientation, finite
 * @param omega Non-NULL finite angular velocity in radians per second
 * @param vehicle Non-NULL vehicle properties; only inertia_kg_m2 is read, and it must be finite
 * @param gains Non-NULL finite gains
 * @param[out] tau_cmd_out Non-NULL torque command
 * @param[out] tau_pd_out Non-NULL PD part of the command, or NULL if not wanted
 */
void tvc_torque_ctrl(quaternion_t q, quaternion_t q_des, const float omega[3],
                     const fc_vehicle_properties_t *vehicle, const tvc_torque_gains_t *gains,
                     float tau_cmd_out[3], float tau_pd_out[3]);

/**
 * @brief Splits a torque command into a roll term and the gimbal torque
 *
 * tau_thr_mag = clamp(tau_cmd.z / t_hat.z, -tau_thr_max, tau_thr_max) and
 * tau_gim = tau_cmd - tau_thr_mag * t_hat. The divisor is passed through tvc_safe_denom(), so a
 * t_hat.z of zero gives a saturated tau_thr_mag, not a division by zero.
 *
 * @param tau_cmd Non-NULL finite torque command
 * @param t_hat Non-NULL finite thrust direction
 * @param tau_thr_max Largest magnitude of tau_thr_mag, finite and non-negative (the MATLAB uses 45)
 * @param[out] tau_thr_mag_out Non-NULL roll term
 * @param[out] tau_gim_out Non-NULL gimbal torque; may be the same array as tau_cmd
 */
void tvc_torque_decomp(const float tau_cmd[3], const float t_hat[3], float tau_thr_max,
                       float *tau_thr_mag_out, float tau_gim_out[3]);

/**
 * @brief Returns the gimbal angles that produce a gimbal torque, and the resulting thrust direction
 *
 * theta_x = clamp(-tau_gim.x / (L * T)) and theta_y = clamp(-tau_gim.y / (L * T)), each to its own
 * limit. The divisor goes through tvc_safe_denom(), so a zero thrust saturates the angles.
 *
 * @param tau_gim Non-NULL finite gimbal torque
 * @param lever_arm_m L, the distance from the centre of mass to the gimbal, finite
 * @param thrust_n T, the thrust, finite
 * @param max_x_rad Largest magnitude of theta_x, finite and non-negative (the MATLAB uses 15 deg)
 * @param max_y_rad Largest magnitude of theta_y, finite and non-negative
 * @param[out] theta_x_rad_out Non-NULL gimbal angle about x
 * @param[out] theta_y_rad_out Non-NULL gimbal angle about y
 * @param[out] t_hat_out Non-NULL thrust direction for those angles
 */
void tvc_gimbal_ctrl(const float tau_gim[3], float lever_arm_m, float thrust_n, float max_x_rad,
                     float max_y_rad, float *theta_x_rad_out, float *theta_y_rad_out,
                     float t_hat_out[3]);

/**
 * @brief Returns the thrust along the gimbal that gives a vertical thrust of tz_req_n
 *
 * Divides by the cosine of the tilt of the body z axis, 1 - 2 (qx^2 + qy^2), floored at 0.1 so a
 * large tilt does not ask for unbounded thrust.
 *
 * @param tz_req_n Requested vertical thrust, finite
 * @param q Orientation, finite
 */
float tvc_gimbal_thrust_from_vertical(float tz_req_n, quaternion_t q);

/**
 * @brief Clears the thrust loop state
 *
 * @param[out] state Non-NULL state to clear
 */
void tvc_thrust_reset(tvc_thrust_state_t *state);

/**
 * @brief Runs one step of the vertical thrust loop
 *
 * err = z_des - z; a_z = PID(err); T_z = m (g + a_z); thrust = clamp(T_z / cos(tilt)).
 *
 * The derivative of the first step after tvc_thrust_reset() is zero. The MATLAB takes it from a
 * previous error of 0, which gives a spike of err / dt on the first step.
 *
 * @param state Non-NULL loop state, updated
 * @param config Non-NULL parameters
 * @param z_pos Measured vertical position, finite
 * @param z_pos_des Desired vertical position, finite
 * @param q Orientation, finite
 * @param dt_s Time since the previous step in seconds; must be positive
 * @param[out] t_z_out Non-NULL vertical thrust before the tilt correction and the limits, or NULL
 * @param[out] z_pos_err_out Non-NULL position error, or NULL
 *
 * @return The thrust along the gimbal in newtons, within [thrust_min_n, thrust_max_n]
 */
float tvc_thrust_ctrl(tvc_thrust_state_t *state, const tvc_thrust_config_t *config, float z_pos,
                      float z_pos_des, quaternion_t q, float dt_s, float *t_z_out,
                      float *z_pos_err_out);

#endif /* ULYSSES_LIB_CONTROLS_TVC */
