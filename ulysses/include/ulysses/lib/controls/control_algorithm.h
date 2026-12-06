#ifndef ULYSSES_LIB_CONTROLS_CONTROL_ALGORITHM
#define ULYSSES_LIB_CONTROLS_CONTROL_ALGORITHM

#include "ulysses/lib/math/quaternion.h"

/**
 * @file
 * One step of the controls team's reference algorithm
 *
 * A C port of control_algorithm.m (version 2, posted by Hannah in the "Control Algorithm Library"
 * thread on #tvr-projects, 22 Nov 2026, after Kenneth Lew's review). The MATLAB file is the
 * reference. Where this file and the MATLAB disagree, the MATLAB wins, so fix the C, except for the
 * thrust axis, which is +z here on purpose (see below).
 *
 * Stages, in the order the MATLAB runs them:
 *  1. torque_ctrl: phi is twice the vector part of q_err = conj(q) * q_des (flipped so the scalar
 *     part is non-negative), tau_pd = -Kp .* phi - Ki .* integral(phi) - Kd .* omega per axis, and
 *     tau_cmd = tau_pd + omega x (I * omega). The integral term is not in the MATLAB. It is off
 *     while torque_ki is 0, which is the default, so the result is the MATLAB's.
 *  2. torque_decomp: tau_thr_mag = clamp(tau_cmd.z / t_prev.z, +-45), tau_gim = tau_cmd -
 *     tau_thr_mag * t_prev, where t_prev is the thrust direction from the previous step.
 *  3. thrust_ctrl: a PID on the z position gives a vertical acceleration, T_z = m * (g + a_z), and
 *     thrust = clamp(T_z / max(1 - 2 * (qx^2 + qy^2), 0.1), 1, 20) newtons.
 *  4. gimbal_ctrl: theta = clamp(-tau_gim.xy / (L * thrust), +-15 degrees), output in degrees, and
 *     t_prev = [-sin(ty), sin(tx) * cos(ty), cos(tx) * cos(ty)] for the next step.
 *
 * Conventions of this module, and what is still open:
 *  - The thrust axis is +z (t_prev starts at [0, 0, 1]), as in gimbal.h and flight_controller.h.
 *    The MATLAB has -z. Only the sign of the z component of the thrust direction is changed.
 *  - The gimbal tilt signs are the MATLAB's: a positive theta_x tilts the thrust toward +y and a
 *    positive theta_y toward -x. gimbal.h has theta_x toward -y and theta_y toward +x, so this
 *    module does not call gimbal.h.
 *  - The gyroscopic term is omega x (I * omega). torque.c uses (I * omega) x omega, the other sign.
 *  - The attitude error is conj(q) * q_des, a body-frame error (Kenneth's fix). torque.c still
 *    uses q_des * conj(q), a world-frame error.
 *  - The torque loop is PD with per-axis gains, and the derivative acts on omega directly. An
 *    integral term exists but is DISABLED: torque_ki is 0, and the MATLAB has none. An axis with a
 *    zero torque_ki keeps its integrator at 0, so switching it on later starts from nothing. The
 *    limit CA_TORQUE_INTEGRAL_MAX is a placeholder to be tuned together with the gain.
 *  - The z loop is a PID on the error with no integrator clamp. Its first step takes the
 *    derivative from a previous error of zero, which gives a one-step kick.
 *  - The servo output is in degrees. PENDING: the servo sign flip of the Simscape model, which the
 *    MATLAB v2 removed. It has to be taken from the Simscape model before the servos are wired.
 *  - PENDING: motor commands, because the characterization data does not exist yet.
 *  - OPEN: with the thrust along +z, theta = -tau_gim / (L * thrust) gives the torque asked for
 *    only if the gimbal pivot is above the centre of mass along +z. With the pivot below it, as in
 *    a rocket with the engine at the bottom, the torque comes out reversed. The MATLAB, with the
 *    thrust along -z, is right for a pivot at +z. Settle this together with the servo sign flip.
 *
 * Wiring into flight_controller_step() is TBD. The needed values (per-axis gains, the z-loop
 * gains, the lever arm L) are not in fc_config_t.
 */

/// Largest torque about the thrust axis, in newton metres (MATLAB: -45 to 45)
#ifndef CA_TAU_THR_MAX_NM
#define CA_TAU_THR_MAX_NM (45.0f)
#endif

/// Largest gimbal angle about each axis, 15 degrees in radians (MATLAB: deg2rad(15))
#ifndef CA_GIMBAL_LIMIT_RAD
#define CA_GIMBAL_LIMIT_RAD (0.2617993877991494f)
#endif

/// Thrust limits in newtons (MATLAB: 1 to 20)
#ifndef CA_THRUST_MIN_N
#define CA_THRUST_MIN_N (1.0f)
#endif
#ifndef CA_THRUST_MAX_N
#define CA_THRUST_MAX_N (20.0f)
#endif

/// Largest magnitude of the torque loop integrator, in radian seconds. A placeholder: the integral
/// term is disabled (torque_ki = 0), so it has not been tuned.
#ifndef CA_TORQUE_INTEGRAL_MAX
#define CA_TORQUE_INTEGRAL_MAX (1.0f)
#endif

/// Gravity used by the thrust loop (MATLAB: 9.8067)
#ifndef CA_GRAVITY_M_S2
#define CA_GRAVITY_M_S2 (9.8067f)
#endif

/// Lowest cosine of the tilt angle the thrust compensation divides by (MATLAB: 0.1)
#ifndef CA_COS_TILT_MIN
#define CA_COS_TILT_MIN (0.1f)
#endif

/// Values the MATLAB takes as arguments
typedef struct ca_params {
    float torque_kp[3];  ///< Gain on the axis error, per axis (column 1 of the MATLAB gains)
    float torque_kd[3];  ///< Gain on the angular rate, per axis (column 2 of the MATLAB gains)
    float torque_ki[3];  ///< Gain on the integral of the axis error, per axis. 0 disables it
    float inertia[3][3]; ///< Inertia tensor in kg m^2
    float lever_arm_m;   ///< L, the distance used to turn gimbal torque into a gimbal angle
    float mass_kg;       ///< Vehicle mass
    float thrust_kp;     ///< z position loop: proportional gain
    float thrust_ki;     ///< z position loop: integral gain
    float thrust_kd;     ///< z position loop: derivative gain
} ca_params_t;

/// What the MATLAB keeps in persistent variables
typedef struct ca_state {
    float t_prev[3]; ///< Thrust direction from the previous step
    float
        phi_integral[3]; ///< Torque loop integral of the axis error, kept at 0 while torque_ki is 0
    float z_integral;    ///< z position error integral
    float z_prev_err;    ///< z position error from the previous step
} ca_state_t;

typedef struct ca_output {
    float tau_thr_mag; ///< Torque about the thrust axis, clamped, in newton metres
    float thrust;      ///< Total thrust in newtons, clamped
    float servo_x_deg; ///< Gimbal command about x in degrees
    float servo_y_deg; ///< Gimbal command about y in degrees
} ca_output_t;

/**
 * @brief Resets the state: t_prev = [0, 0, 1], the torque integrators and the z loop cleared
 *
 * @param[out] state Non-NULL state to reset
 */
void control_algorithm_init(ca_state_t *state);

/**
 * @brief Runs one step of the algorithm
 *
 * All inputs must be finite, q and q_des must be non-zero, the fields of params must be finite and
 * mass_kg must be positive, otherwise the assert handler is called. The fields of params are
 * checked because a NaN would not fail on its own: the clamps drop it and return a limit, for
 * example a servo pinned at -15 degrees. dt_s replaces the MATLAB's fixed sample time Ts.
 *
 * @param state Non-NULL state, updated
 * @param params Non-NULL values for this step
 * @param q Measured orientation
 * @param q_des Desired orientation
 * @param omega Non-NULL angular velocity in radians per second
 * @param z_pos Measured z position in metres
 * @param z_pos_des Desired z position in metres
 * @param dt_s Time since the previous step in seconds; must be positive
 * @param[out] out Non-NULL result
 */
void control_algorithm_step(ca_state_t *state, const ca_params_t *params, quaternion_t q,
                            quaternion_t q_des, const float omega[3], float z_pos, float z_pos_des,
                            float dt_s, ca_output_t *out);

#endif /* ULYSSES_LIB_CONTROLS_CONTROL_ALGORITHM */
