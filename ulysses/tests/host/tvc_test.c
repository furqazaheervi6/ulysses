// Host tests for lib/controls/tvc.c. Not part of the firmware build. From the repo root:
//
//   cc -std=c11 -Wall -Wextra -Wpedantic -Werror -Iulysses/include
//      ulysses/tests/host/tvc_test.c ulysses/lib/controls/tvc.c ulysses/lib/controls/pid.c -lm
//      -o tvc_test
//   ./tvc_test

#include <float.h>
#include <math.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>

#include "ulysses/lib/assert.h"
#include "ulysses/lib/controls/tvc.h"

#define TEST_PI (3.14159265358979f)

static int failures;
static int checks;
static jmp_buf assert_jump;
static int expect_assert;

// Replaces the weak default handler, which spins forever
void ulysses_assert_handler(const char *file, uint64_t line, const char *message)
{
    if (expect_assert) {
        longjmp(assert_jump, 1);
    }
    fprintf(stderr, "unexpected assert at %s:%llu: %s\n", file, (unsigned long long)line, message);
    exit(2);
}

#define CHECK(cond)                                                         \
    do {                                                                    \
        checks++;                                                           \
        if (!(cond)) {                                                      \
            failures++;                                                     \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        }                                                                   \
    } while (0)

#define CHECK_NEAR(a, b, tol) CHECK(fabsf((a) - (b)) <= (tol))

#define CHECK_ASSERTS(stmt)              \
    do {                                 \
        expect_assert = 1;               \
        int fired = setjmp(assert_jump); \
        if (!fired) {                    \
            stmt;                        \
        }                                \
        expect_assert = 0;               \
        CHECK(fired);                    \
    } while (0)

static const quaternion_t Q_IDENTITY = {.q = {1.0f, 0.0f, 0.0f, 0.0f}};

static quaternion_t about_axis(int axis, float angle)
{
    quaternion_t q = {.q = {cosf(angle / 2.0f), 0.0f, 0.0f, 0.0f}};
    q.v[axis] = sinf(angle / 2.0f);
    return q;
}

static fc_vehicle_properties_t vehicle(void)
{
    fc_vehicle_properties_t v = {0};
    v.inertia_kg_m2[0][0] = 0.10f;
    v.inertia_kg_m2[1][1] = 0.12f;
    v.inertia_kg_m2[2][2] = 0.02f;
    v.inertia_kg_m2[0][1] = v.inertia_kg_m2[1][0] = 0.003f;
    return v;
}

static void test_safe_denom(void)
{
    CHECK(tvc_safe_denom(2.0f) == 2.0f);
    CHECK(tvc_safe_denom(-2.0f) == -2.0f);
    CHECK(tvc_safe_denom(0.0f) > 0.0f);
    CHECK(tvc_safe_denom(-0.0f) > 0.0f);
    CHECK(tvc_safe_denom(1e-20f) == tvc_safe_denom(0.0f));
    CHECK(tvc_safe_denom(-1e-20f) == -tvc_safe_denom(0.0f));
    CHECK_ASSERTS(tvc_safe_denom(NAN));
}

static void test_thrust_direction(void)
{
    float t[3];
    tvc_thrust_direction(0.0f, 0.0f, t);
    CHECK_NEAR(t[0], 0.0f, 1e-7f);
    CHECK_NEAR(t[1], 0.0f, 1e-7f);
    CHECK_NEAR(t[2], -1.0f, 1e-7f);

    // Positive tx tilts toward +y, positive ty toward -x
    tvc_thrust_direction(0.1f, 0.0f, t);
    CHECK(t[1] > 0.0f);
    tvc_thrust_direction(0.0f, 0.1f, t);
    CHECK(t[0] < 0.0f);

    tvc_thrust_direction(0.2f, -0.15f, t);
    CHECK_NEAR(t[0] * t[0] + t[1] * t[1] + t[2] * t[2], 1.0f, 1e-6f);
}

static void test_axis_error(void)
{
    float e[3];
    tvc_axis_error(Q_IDENTITY, Q_IDENTITY, e);
    CHECK(e[0] == 0.0f && e[1] == 0.0f && e[2] == 0.0f);

    // conj(q) * q_des with q = identity is q_des: 2 * sin(angle / 2) about the axis
    tvc_axis_error(Q_IDENTITY, about_axis(1, 0.2f), e);
    CHECK_NEAR(e[1], 2.0f * sinf(0.1f), 1e-6f);
    CHECK_NEAR(e[0], 0.0f, 1e-7f);

    // q_des and -q_des are the same rotation and give the same error
    quaternion_t neg = about_axis(1, 0.2f);
    for (int i = 0; i < 4; i++) {
        neg.q[i] = -neg.q[i];
    }
    float e2[3];
    tvc_axis_error(Q_IDENTITY, neg, e2);
    CHECK_NEAR(e2[1], e[1], 1e-7f);

    // More than a half turn away takes the short way round, so the sign flips
    tvc_axis_error(Q_IDENTITY, about_axis(2, 3.5f), e);
    CHECK(e[2] < 0.0f);

    // The error is in the body frame: a body already yawed by 90 deg that must pitch in the world
    // by the same angle as an identity body gets the rotation about a different body axis
    quaternion_t q = about_axis(2, TEST_PI / 2.0f);
    tvc_axis_error(q, quaternion_multiply(about_axis(0, 0.2f), q), e);
    CHECK(fabsf(e[1]) > 0.19f && fabsf(e[0]) < 1e-5f);

    CHECK_ASSERTS(tvc_axis_error(Q_IDENTITY, (quaternion_t){.q = {NAN, 0, 0, 0}}, e));
}

static void test_torque_ctrl(void)
{
    fc_vehicle_properties_t v = vehicle();
    tvc_torque_gains_t g = {.kp = {1.0f, 2.0f, 3.0f}, .kd = {0.1f, 0.2f, 0.3f}};
    float tau[3];
    float pd[3];

    // At rest on target: no torque
    float zero[3] = {0};
    tvc_torque_ctrl(Q_IDENTITY, Q_IDENTITY, zero, &v, &g, tau, pd);
    CHECK(tau[0] == 0.0f && tau[1] == 0.0f && tau[2] == 0.0f);

    // PD part: -kp * err - kd * omega, element by element
    float w[3] = {0.0f, 0.0f, 0.5f};
    tvc_torque_ctrl(Q_IDENTITY, about_axis(1, 0.2f), w, &v, &g, tau, pd);
    CHECK_NEAR(pd[0], 0.0f, 1e-6f);
    CHECK_NEAR(pd[1], -2.0f * 2.0f * sinf(0.1f), 1e-6f);
    CHECK_NEAR(pd[2], -0.3f * 0.5f, 1e-6f);

    // Spinning about a principal axis has no gyroscopic term; a tilted spin has one
    fc_vehicle_properties_t diag = vehicle();
    diag.inertia_kg_m2[0][1] = diag.inertia_kg_m2[1][0] = 0.0f;
    tvc_torque_ctrl(Q_IDENTITY, Q_IDENTITY, w, &diag, &g, tau, pd);
    CHECK_NEAR(tau[0], pd[0], 1e-7f);
    CHECK_NEAR(tau[1], pd[1], 1e-7f);
    float w2[3] = {1.0f, 2.0f, 0.0f};
    tvc_torque_ctrl(Q_IDENTITY, Q_IDENTITY, w2, &diag, &g, tau, pd);
    // omega x (I omega) = (0, 0, w0 * I11 * w1 - w1 * I00 * w0) = 2 * 0.12 - 2 * 0.10 = 0.04
    CHECK_NEAR(tau[2] - pd[2], 0.04f, 1e-6f);

    // pd output is optional
    tvc_torque_ctrl(Q_IDENTITY, Q_IDENTITY, w2, &diag, &g, tau, NULL);
}

static void test_torque_decomp(void)
{
    float tau[3] = {0.4f, -0.3f, 2.0f};
    float t_hat[3] = {0.1f, 0.2f, -0.9f};
    float mag;
    float gim[3];

    tvc_torque_decomp(tau, t_hat, 45.0f, &mag, gim);
    CHECK_NEAR(mag, 2.0f / -0.9f, 1e-6f);
    for (int i = 0; i < 3; i++) {
        CHECK_NEAR(gim[i] + mag * t_hat[i], tau[i], 1e-6f);
    }
    // The roll term takes all of z, so the gimbal torque has no z
    CHECK_NEAR(gim[2], 0.0f, 1e-6f);

    // Clamped; the gimbal torque takes the rest
    tvc_torque_decomp(tau, t_hat, 1.0f, &mag, gim);
    CHECK(mag == -1.0f);
    CHECK_NEAR(gim[2], 2.0f - 0.9f, 1e-6f);

    // A thrust direction with no z component saturates instead of dividing by zero
    float flat[3] = {1.0f, 0.0f, 0.0f};
    tvc_torque_decomp(tau, flat, 45.0f, &mag, gim);
    CHECK(mag == 45.0f);

    // The output may be tau_cmd itself
    float inplace[3] = {tau[0], tau[1], tau[2]};
    tvc_torque_decomp(inplace, t_hat, 45.0f, &mag, inplace);
    CHECK_NEAR(inplace[0], 0.4f - mag * 0.1f, 1e-6f);

    CHECK_ASSERTS(tvc_torque_decomp(tau, t_hat, -1.0f, &mag, gim));
}

static void test_gimbal_ctrl(void)
{
    float tau[3] = {0.1f, -0.2f, 5.0f};
    float tx;
    float ty;
    float t[3];

    // angle = -tau / (L * T); the z torque plays no part
    tvc_gimbal_ctrl(tau, 0.5f, 10.0f, 0.5f, 0.5f, &tx, &ty, t);
    CHECK_NEAR(tx, -0.1f / 5.0f, 1e-7f);
    CHECK_NEAR(ty, 0.2f / 5.0f, 1e-7f);
    float expect[3];
    tvc_thrust_direction(tx, ty, expect);
    for (int i = 0; i < 3; i++) {
        CHECK_NEAR(t[i], expect[i], 1e-7f);
    }

    // Each axis clamps to its own limit
    float big[3] = {100.0f, -100.0f, 0.0f};
    tvc_gimbal_ctrl(big, 0.5f, 10.0f, 0.26f, 0.1f, &tx, &ty, t);
    CHECK(tx == -0.26f);
    CHECK(ty == 0.1f);

    // Zero thrust saturates instead of dividing by zero
    tvc_gimbal_ctrl(tau, 0.5f, 0.0f, 0.26f, 0.26f, &tx, &ty, t);
    CHECK(tx == -0.26f && ty == 0.26f);
    // and zero torque at zero thrust gives zero, not NaN
    float none[3] = {0};
    tvc_gimbal_ctrl(none, 0.5f, 0.0f, 0.26f, 0.26f, &tx, &ty, t);
    CHECK(tx == 0.0f && ty == 0.0f);

    CHECK_ASSERTS(tvc_gimbal_ctrl(tau, 0.5f, 10.0f, -0.1f, 0.1f, &tx, &ty, t));
}

static void test_thrust_from_vertical(void)
{
    CHECK_NEAR(tvc_gimbal_thrust_from_vertical(10.0f, Q_IDENTITY), 10.0f, 1e-6f);

    // Tilted 60 deg about x: cos(tilt) = 0.5
    CHECK_NEAR(tvc_gimbal_thrust_from_vertical(10.0f, about_axis(0, TEST_PI / 3.0f)), 20.0f,
               1e-4f);

    // Tilted past the floor: divided by 0.1 at most
    CHECK_NEAR(tvc_gimbal_thrust_from_vertical(10.0f, about_axis(0, TEST_PI)), 100.0f, 1e-4f);
}

static tvc_thrust_config_t thrust_config(void)
{
    return (tvc_thrust_config_t){.mass_kg = 1.5f,
                                 .gravity_m_s2 = 9.8067f,
                                 .kp = 2.0f,
                                 .ki = 0.5f,
                                 .kd = 1.0f,
                                 .integral_limit = FLT_MAX,
                                 .thrust_min_n = 1.0f,
                                 .thrust_max_n = 20.0f};
}

static void test_thrust_ctrl(void)
{
    tvc_thrust_config_t c = thrust_config();
    tvc_thrust_state_t s;
    tvc_thrust_reset(&s);
    float t_z;
    float err;

    // On target: hover thrust m * g
    float t = tvc_thrust_ctrl(&s, &c, 1.0f, 1.0f, Q_IDENTITY, 0.01f, &t_z, &err);
    CHECK_NEAR(t, 1.5f * 9.8067f, 1e-4f);
    CHECK_NEAR(t_z, 1.5f * 9.8067f, 1e-4f);
    CHECK(err == 0.0f);

    // First step after reset has no derivative term; later steps do
    tvc_thrust_reset(&s);
    c.kp = 0.0f;
    c.ki = 0.0f;
    c.kd = 1.0f;
    tvc_thrust_ctrl(&s, &c, 0.0f, 1.0f, Q_IDENTITY, 0.1f, &t_z, &err);
    CHECK_NEAR(t_z, 1.5f * 9.8067f, 1e-4f);
    tvc_thrust_ctrl(&s, &c, 0.0f, 1.2f, Q_IDENTITY, 0.1f, &t_z, &err);
    CHECK_NEAR(err, 1.2f, 1e-6f);
    CHECK_NEAR(t_z, 1.5f * (9.8067f + (1.2f - 1.0f) / 0.1f), 1e-3f);

    // The integrator accumulates error * dt
    tvc_thrust_reset(&s);
    c = thrust_config();
    c.kp = 0.0f;
    c.kd = 0.0f;
    c.ki = 1.0f;
    for (int i = 0; i < 4; i++) {
        tvc_thrust_ctrl(&s, &c, 0.0f, 1.0f, Q_IDENTITY, 0.25f, &t_z, &err);
    }
    CHECK_NEAR(t_z, 1.5f * (9.8067f + 1.0f), 1e-4f);

    // Anti-windup limit caps the integrator
    tvc_thrust_reset(&s);
    c.integral_limit = 0.5f;
    for (int i = 0; i < 100; i++) {
        tvc_thrust_ctrl(&s, &c, 0.0f, 1.0f, Q_IDENTITY, 0.25f, &t_z, &err);
    }
    CHECK_NEAR(t_z, 1.5f * (9.8067f + 0.5f), 1e-4f);

    // Output limits
    tvc_thrust_reset(&s);
    c = thrust_config();
    CHECK(tvc_thrust_ctrl(&s, &c, 0.0f, 100.0f, Q_IDENTITY, 0.01f, NULL, NULL) == 20.0f);
    tvc_thrust_reset(&s);
    CHECK(tvc_thrust_ctrl(&s, &c, 100.0f, 0.0f, Q_IDENTITY, 0.01f, NULL, NULL) == 1.0f);

    // Tilt correction applies before the limits
    tvc_thrust_reset(&s);
    t = tvc_thrust_ctrl(&s, &c, 0.0f, 0.0f, about_axis(0, TEST_PI / 3.0f), 0.01f, &t_z, NULL);
    CHECK_NEAR(t_z, 1.5f * 9.8067f, 1e-4f);
    CHECK_NEAR(t, fminf(2.0f * 1.5f * 9.8067f, 20.0f), 1e-3f);

    CHECK_ASSERTS(tvc_thrust_ctrl(&s, &c, 0.0f, 0.0f, Q_IDENTITY, 0.0f, NULL, NULL));
    CHECK_ASSERTS(tvc_thrust_ctrl(&s, &c, 0.0f, 0.0f, Q_IDENTITY, NAN, NULL, NULL));
    c.mass_kg = 0.0f;
    CHECK_ASSERTS(tvc_thrust_ctrl(&s, &c, 0.0f, 0.0f, Q_IDENTITY, 0.01f, NULL, NULL));
}

int main(void)
{
    test_safe_denom();
    test_thrust_direction();
    test_axis_error();
    test_torque_ctrl();
    test_torque_decomp();
    test_gimbal_ctrl();
    test_thrust_from_vertical();
    test_thrust_ctrl();

    printf("%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
