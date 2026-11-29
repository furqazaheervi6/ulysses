#ifndef ULYSSES_LIB_CONTROLS_TORQUE
#define ULYSSES_LIB_CONTROLS_TORQUE

#include "ulysses/lib/controls/flight_config.h"

#include "ulysses/lib/math/quaternion.h"

/**
 * @file
 * Attitude torque command and its split between roll and the gimbal
 *
 * Source: the control architecture page of the UBC Rocket docs, followed as written:
 *
 *   q_err    = q_des * conj(q_meas)
 *   phi      = rotation vector of q_err
 *   tau_gyro = (MMOI * omega) x omega
 *   tau_cmd  = tau_gyro + phi
 *   tau_roll = (tau_cmd . t_hat) * t_hat
 *   tau_gim  = tau_cmd - tau_roll
 *
 * Open points in that page, which these functions do not resolve:
 *  - q_err, and so phi, is a world-frame rotation (see flight_controller.h). The page does not say
 *    which frame omega, MMOI and t_hat are in. The sum and the split are only meaningful if all
 *    vectors are in one frame. If omega and t_hat are in the body frame, that holds only while the
 *    body and world axes are aligned.
 *  - Euler's equation, tau = I * d(omega)/dt + omega x (I * omega), cancels the gyroscopic term
 *    with omega x (I * omega). The page has the operands the other way round, which gives the
 *    opposite sign. Confirm with the controls team before this drives hardware.
 *  - phi is in radians and is added to a torque, which amounts to a gain of 1 N m per radian. The
 *    page leaves the PID out, so there are no gains and no rate damping here.
 *  - The page calls MMOI a scalar, which would make tau_gyro always zero. These functions use the
 *    3x3 inertia_kg_m2 of fc_vehicle_properties_t.
 *
 * flight_controller_step() does not call these functions yet.
 *
 * Vectors are indexed (x, y, z). Output arrays may be the same arrays as the vector inputs.
 */

/**
 * @brief Returns the attitude error as a rotation vector
 *
 * phi is the rotation vector of q_des * conj(q_meas): the shortest rotation, expressed in the world
 * frame, that takes the measured orientation to the desired one.
 *
 * @param q_des Desired orientation, finite and non-zero
 * @param q_meas Measured orientation, finite and non-zero
 * @param[out] phi_out Non-NULL rotation vector in radians, of length at most pi
 */
void torque_attitude_error(quaternion_t q_des, quaternion_t q_meas, float phi_out[3]);

/**
 * @brief Returns the gyroscopic term (MMOI * omega) x omega, in the order the docs write it
 *
 * See the file comment about the sign of this term.
 *
 * The whole vehicle struct is taken, not the matrix alone, because C11 does not convert a non-const
 * 3x3 array to a const one without a warning.
 *
 * @param vehicle Non-NULL vehicle properties; only inertia_kg_m2 is read, and it must be finite
 * @param omega Non-NULL finite angular velocity in radians per second
 * @param[out] tau_gyro_out Non-NULL torque in newton metres
 */
void torque_gyroscopic(const fc_vehicle_properties_t *vehicle, const float omega[3],
                       float tau_gyro_out[3]);

/**
 * @brief Returns the torque command tau_gyro + phi
 *
 * @param q_des Desired orientation, finite and non-zero
 * @param q_meas Measured orientation, finite and non-zero
 * @param vehicle Non-NULL vehicle properties, see torque_gyroscopic()
 * @param omega Non-NULL finite angular velocity in radians per second
 * @param[out] tau_cmd_out Non-NULL torque command
 */
void torque_command(quaternion_t q_des, quaternion_t q_meas, const fc_vehicle_properties_t *vehicle,
                    const float omega[3], float tau_cmd_out[3]);

/**
 * @brief Splits a torque command into the part along the thrust and the rest
 *
 * The part along the thrust direction is the roll torque, which the docs give to the propeller
 * speeds. The rest is perpendicular to the thrust and is for the gimbal. The two add up to
 * tau_cmd.
 *
 * @param tau_cmd Non-NULL finite torque command
 * @param t_hat Non-NULL unit thrust direction, in the same frame as tau_cmd. Otherwise the assert
 *              handler is called.
 * @param[out] tau_roll_out Non-NULL torque along t_hat
 * @param[out] tau_gim_out Non-NULL torque perpendicular to t_hat; must not be the same array as
 *                         tau_roll_out
 */
void torque_split(const float tau_cmd[3], const float t_hat[3], float tau_roll_out[3],
                  float tau_gim_out[3]);

#endif /* ULYSSES_LIB_CONTROLS_TORQUE */
