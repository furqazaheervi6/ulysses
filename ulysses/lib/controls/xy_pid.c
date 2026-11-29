#include <stdbool.h>
#include <stddef.h>

#include "ulysses/lib/assert.h"
#include "ulysses/lib/controls/xy_pid.h"

static float clamp_symmetric(float value, float limit)
{
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

/**
 * One single-axis PID update. Returns true if the output was clamped.
 */
static bool axis_step(float *integral, const xy_pid_axis_gains_t *gains, float error,
                      float error_rate, float dt_s, float *out)
{
    ULYSSES_ASSERT(gains->integral_limit >= 0.0f, "Integral limit must be non-negative");
    ULYSSES_ASSERT(gains->output_limit > 0.0f, "Output limit must be positive");

    float next_integral = clamp_symmetric(*integral + error * dt_s, gains->integral_limit);
    float raw = gains->kp * error + gains->ki * next_integral + gains->kd * error_rate;

    bool saturated = raw > gains->output_limit || raw < -gains->output_limit;
    // Hold the integrator while the output is clamped and the error pushes further into the
    // limit, so it does not wind up.
    if (saturated && gains->ki * error * raw > 0.0f) {
        next_integral = *integral;
        raw = gains->kp * error + gains->ki * next_integral + gains->kd * error_rate;
    }

    *integral = next_integral;
    *out = clamp_symmetric(raw, gains->output_limit);
    return saturated;
}

void xy_pid_reset(xy_pid_state_t *state)
{
    ULYSSES_ASSERT(state != NULL, "PID state must be non NULL");

    state->integral[XY_PID_X] = 0.0f;
    state->integral[XY_PID_Y] = 0.0f;
}

unsigned xy_pid_step(xy_pid_state_t *state, const xy_pid_gains_t *gains, const float error[2],
                     const float error_rate[2], float dt_s, float out[2])
{
    ULYSSES_ASSERT(state != NULL, "PID state must be non NULL");
    ULYSSES_ASSERT(gains != NULL, "PID gains must be non NULL");
    ULYSSES_ASSERT(error != NULL && error_rate != NULL, "PID inputs must be non NULL");
    ULYSSES_ASSERT(out != NULL, "PID output must be non NULL");
    ULYSSES_ASSERT(dt_s > 0.0f, "Time step must be positive");

    unsigned saturated = 0u;
    if (axis_step(&state->integral[XY_PID_X], &gains->x, error[XY_PID_X], error_rate[XY_PID_X],
                  dt_s, &out[XY_PID_X])) {
        saturated |= XY_PID_SATURATED_X;
    }
    if (axis_step(&state->integral[XY_PID_Y], &gains->y, error[XY_PID_Y], error_rate[XY_PID_Y],
                  dt_s, &out[XY_PID_Y])) {
        saturated |= XY_PID_SATURATED_Y;
    }

    return saturated;
}

unsigned xy_pid_run(xy_pid_state_t *state, const xy_pid_gains_t *gains, const xy_pid_io_t *io,
                    const float setpoint[2], float dt_s)
{
    ULYSSES_ASSERT(io != NULL, "PID io must be non NULL");
    ULYSSES_ASSERT(io->get_measurement != NULL && io->get_measurement_rate != NULL &&
                       io->set_command != NULL,
                   "PID io functions must be non NULL");
    ULYSSES_ASSERT(setpoint != NULL, "PID setpoint must be non NULL");

    float measurement[2];
    float rate[2];
    io->get_measurement(io->ctx, measurement);
    io->get_measurement_rate(io->ctx, rate);

    const float error[2] = {setpoint[XY_PID_X] - measurement[XY_PID_X],
                            setpoint[XY_PID_Y] - measurement[XY_PID_Y]};
    const float error_rate[2] = {-rate[XY_PID_X], -rate[XY_PID_Y]};

    float command[2];
    unsigned saturated = xy_pid_step(state, gains, error, error_rate, dt_s, command);
    io->set_command(io->ctx, command);

    return saturated;
}
