#ifndef ULYSSES_LIB_CONTROLS_THRUST
#define ULYSSES_LIB_CONTROLS_THRUST

#include <stdbool.h>

/**
 * @file
 * Desired thrust direction and thrust magnitude
 *
 * Source: the control architecture page of the UBC Rocket docs, followed as written:
 *
 *   t_perp    = cross(tau_gim, r_gim) / |r_gim|^2
 *   t_par     = sqrt(|t|^2 - |t_perp|^2) * r_gim / |r_gim|
 *   t_des     = t_perp + t_par
 *   t_des_hat = t_des / |t_des|
 *
 *   t_mag     = m * (a . t_hat)
 *
 * Open points in that page, which these functions do not resolve:
 *  - The page only calls r_gim the vector describing the orientation of the gimbal. When r_gim
 *    points from the centre of mass to the gimbal, r_gim x t_perp is the part of tau_gim
 *    perpendicular to r_gim, so the torque is right. t_par then points the thrust toward the gimbal
 *    as well, which is opposite to a motor that pushes the vehicle from that end. Confirm the signs
 *    with the controls team before this drives hardware.
 *  - gimbal_angles_from_thrust() requires a positive z component, so its input can only come from
 *    here if r_gim points toward +z.
 *  - The page does not say where the thrust t comes from, or in which order the steps run: tau_gim
 *    is used here before the page computes it.
 *  - The page does not say whether the acceleration a includes gravity, or which frame it is in. It
 *    must be in the frame of t_hat. It is measured, so t_mag estimates the present thrust and is
 *    not a command.
 *
 * flight_controller_step() does not call these functions yet.
 */

/**
 * @brief Returns the direction to point the thrust in to produce a gimbal torque
 *
 * Only the length of t is used. The part of tau_gim along r_gim cannot be produced by moving the
 * thrust and has no effect.
 *
 * A torque that needs more sideways force than the whole thrust is a normal situation, for example
 * with a large attitude error or a low thrust, so it is reported to the caller instead of calling
 * the assert handler. The caller must check the result.
 *
 * @param tau_gim Non-NULL finite gimbal torque in newton metres
 * @param r_gim Non-NULL finite, non-zero gimbal vector in metres, see the file comment
 * @param t Non-NULL finite thrust in newtons
 * @param[out] t_des_hat_out Non-NULL unit desired thrust direction; left unchanged if false is
 *                           returned
 *
 * @retval true t_des_hat_out was written
 * @retval false The thrust is zero, or too small to produce the torque
 */
bool thrust_desired_direction(const float tau_gim[3], const float r_gim[3], const float t[3],
                              float t_des_hat_out[3]);

/**
 * @brief Returns the thrust magnitude m * (a . t_hat)
 *
 * @param mass_kg Vehicle mass in kilograms, finite and positive
 * @param accel Non-NULL finite acceleration in metres per second squared
 * @param t_hat Non-NULL unit thrust direction, in the frame of accel
 *
 * @return Thrust along t_hat in newtons; negative if the acceleration points against t_hat
 */
float thrust_magnitude(float mass_kg, const float accel[3], const float t_hat[3]);

#endif /* ULYSSES_LIB_CONTROLS_THRUST */
