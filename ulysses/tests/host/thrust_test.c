// Host tests for lib/controls/thrust.c. Not part of the firmware build. From the repo root:
//
//   cc -std=c11 -Wall -Wextra -Wpedantic -Werror -Iulysses/include
//      ulysses/tests/host/thrust_test.c ulysses/lib/controls/thrust.c -lm -o thrust_test
//   ./thrust_test

#include <math.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>

#include "ulysses/lib/assert.h"
#include "ulysses/lib/controls/thrust.h"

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

static float dot(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static void cross(const float a[3], const float b[3], float out[3])
{
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

// Uniform in [-1, 1], with a fixed seed so a failure can be repeated
static float random_unit_range(void)
{
    static uint32_t state = 12345u;
    state = state * 1664525u + 1013904223u;
    return (float)(state >> 8) / (float)(1u << 23) - 1.0f;
}

static void test_known_direction(void)
{
    // Gimbal 0.2 m along -z, 0.5 Nm about x, 10 N of thrust: 2.5 N sideways along y
    const float tau[3] = {0.5f, 0.0f, 0.0f};
    const float r[3] = {0.0f, 0.0f, -0.2f};
    const float t[3] = {0.0f, 0.0f, 10.0f};
    float out[3];

    CHECK(thrust_desired_direction(tau, r, t, out));
    CHECK_NEAR(out[0], 0.0f, 1e-6f);
    CHECK_NEAR(out[1], 0.25f, 1e-6f);
    CHECK_NEAR(out[2], -sqrtf(1.0f - 0.0625f), 1e-6f);
}

static void test_no_torque_points_along_r(void)
{
    const float zero[3] = {0.0f, 0.0f, 0.0f};
    const float r[3] = {0.0f, 3.0f, 4.0f};
    const float t[3] = {7.0f, 0.0f, 0.0f};
    float out[3];

    CHECK(thrust_desired_direction(zero, r, t, out));
    CHECK_NEAR(out[0], 0.0f, 1e-6f);
    CHECK_NEAR(out[1], 0.6f, 1e-6f);
    CHECK_NEAR(out[2], 0.8f, 1e-6f);

    // A torque along r cannot be produced and changes nothing
    const float along[3] = {0.0f, 0.3f, 0.4f};
    CHECK(thrust_desired_direction(along, r, t, out));
    CHECK_NEAR(out[1], 0.6f, 1e-6f);
    CHECK_NEAR(out[2], 0.8f, 1e-6f);
}

static void test_only_the_length_of_t_matters(void)
{
    const float tau[3] = {0.2f, -0.1f, 0.0f};
    const float r[3] = {0.0f, 0.0f, 0.25f};
    const float along_x[3] = {8.0f, 0.0f, 0.0f};
    const float along_z[3] = {0.0f, 0.0f, -8.0f};
    float a[3];
    float b[3];

    CHECK(thrust_desired_direction(tau, r, along_x, a));
    CHECK(thrust_desired_direction(tau, r, along_z, b));
    for (int i = 0; i < 3; i++) {
        CHECK_NEAR(a[i], b[i], 1e-7f);
    }
}

// The point of the formula: the thrust applied at r_gim produces the perpendicular part of tau_gim
static void test_random_torque_is_produced(void)
{
    int produced = 0;
    for (int n = 0; n < 20000; n++) {
        float tau[3];
        float r[3];
        for (int i = 0; i < 3; i++) {
            tau[i] = random_unit_range();
            r[i] = random_unit_range() * 0.5f;
        }
        float magnitude = 1.0f + 19.0f * fabsf(random_unit_range());
        const float t[3] = {0.0f, magnitude, 0.0f};
        float r_sq = dot(r, r);
        if (r_sq < 0.01f) {
            continue;
        }

        float out[3] = {9.0f, 9.0f, 9.0f};
        if (!thrust_desired_direction(tau, r, t, out)) {
            // Only allowed when the sideways force needed is more than the thrust
            float along = dot(tau, r) / r_sq;
            float perp_tau[3] = {tau[0] - along * r[0], tau[1] - along * r[1],
                                 tau[2] - along * r[2]};
            CHECK(sqrtf(dot(perp_tau, perp_tau) / r_sq) > magnitude * 0.999f);
            CHECK(out[0] == 9.0f && out[1] == 9.0f && out[2] == 9.0f);
            continue;
        }
        produced++;

        CHECK_NEAR(sqrtf(dot(out, out)), 1.0f, 1e-5f);
        CHECK(dot(out, r) >= -1e-5f);

        float force[3] = {magnitude * out[0], magnitude * out[1], magnitude * out[2]};
        float torque[3];
        cross(r, force, torque);
        float along = dot(tau, r) / r_sq;
        for (int i = 0; i < 3; i++) {
            CHECK_NEAR(torque[i], tau[i] - along * r[i], 2e-4f);
        }
    }
    CHECK(produced > 10000);
}

static void test_limits(void)
{
    const float r[3] = {0.0f, 0.0f, 1.0f};
    const float t[3] = {0.0f, 0.0f, 10.0f};
    float out[3] = {9.0f, 9.0f, 9.0f};

    // Exactly the whole thrust sideways is still possible
    const float full[3] = {10.0f, 0.0f, 0.0f};
    CHECK(thrust_desired_direction(full, r, t, out));
    CHECK_NEAR(out[0], 0.0f, 1e-6f);
    CHECK_NEAR(out[1], -1.0f, 1e-6f);
    CHECK_NEAR(out[2], 0.0f, 1e-3f);

    // More than that is reported, and the output is left alone
    float kept[3] = {9.0f, 9.0f, 9.0f};
    const float too_much[3] = {10.1f, 0.0f, 0.0f};
    CHECK(!thrust_desired_direction(too_much, r, t, kept));
    CHECK(kept[0] == 9.0f && kept[1] == 9.0f && kept[2] == 9.0f);

    // A huge torque overflows the square and is reported too
    const float huge[3] = {1e30f, 0.0f, 0.0f};
    CHECK(!thrust_desired_direction(huge, r, t, kept));

    // No thrust, with or without torque
    const float none[3] = {0.0f, 0.0f, 0.0f};
    CHECK(!thrust_desired_direction(none, r, none, kept));
    CHECK(!thrust_desired_direction(full, r, none, kept));
    CHECK(kept[0] == 9.0f && kept[1] == 9.0f && kept[2] == 9.0f);
}

static void test_output_may_alias_an_input(void)
{
    float tau[3] = {0.5f, 0.0f, 0.0f};
    const float r[3] = {0.0f, 0.0f, -0.2f};
    const float t[3] = {0.0f, 0.0f, 10.0f};

    CHECK(thrust_desired_direction(tau, r, t, tau));
    CHECK_NEAR(tau[1], 0.25f, 1e-6f);
}

static void test_direction_asserts(void)
{
    const float ok[3] = {0.0f, 0.0f, 1.0f};
    const float zero[3] = {0.0f, 0.0f, 0.0f};
    const float bad_nan[3] = {NAN, 0.0f, 0.0f};
    const float bad_inf[3] = {0.0f, INFINITY, 0.0f};
    float out[3];

    CHECK_ASSERTS(thrust_desired_direction(NULL, ok, ok, out));
    CHECK_ASSERTS(thrust_desired_direction(ok, NULL, ok, out));
    CHECK_ASSERTS(thrust_desired_direction(ok, ok, NULL, out));
    CHECK_ASSERTS(thrust_desired_direction(ok, ok, ok, NULL));
    CHECK_ASSERTS(thrust_desired_direction(bad_nan, ok, ok, out));
    CHECK_ASSERTS(thrust_desired_direction(ok, bad_inf, ok, out));
    CHECK_ASSERTS(thrust_desired_direction(ok, ok, bad_nan, out));
    CHECK_ASSERTS(thrust_desired_direction(ok, zero, ok, out));
}

static void test_magnitude(void)
{
    const float up[3] = {0.0f, 0.0f, 1.0f};
    const float accel[3] = {0.0f, 0.0f, 9.81f};

    CHECK_NEAR(thrust_magnitude(2.0f, accel, up), 19.62f, 1e-5f);

    const float down[3] = {0.0f, 0.0f, -1.0f};
    CHECK_NEAR(thrust_magnitude(2.0f, accel, down), -19.62f, 1e-5f);

    const float side[3] = {1.0f, 0.0f, 0.0f};
    CHECK_NEAR(thrust_magnitude(2.0f, accel, side), 0.0f, 1e-6f);

    const float tilted[3] = {0.6f, 0.0f, 0.8f};
    const float mixed[3] = {1.0f, 5.0f, 2.0f};
    CHECK_NEAR(thrust_magnitude(3.0f, mixed, tilted), 3.0f * (0.6f + 1.6f), 1e-5f);
}

static void test_magnitude_asserts(void)
{
    const float up[3] = {0.0f, 0.0f, 1.0f};
    const float long_vector[3] = {0.0f, 0.0f, 2.0f};
    const float bad_nan[3] = {NAN, 0.0f, 0.0f};

    CHECK_ASSERTS(thrust_magnitude(1.0f, NULL, up));
    CHECK_ASSERTS(thrust_magnitude(1.0f, up, NULL));
    CHECK_ASSERTS(thrust_magnitude(0.0f, up, up));
    CHECK_ASSERTS(thrust_magnitude(-1.0f, up, up));
    CHECK_ASSERTS(thrust_magnitude(NAN, up, up));
    CHECK_ASSERTS(thrust_magnitude(1.0f, bad_nan, up));
    CHECK_ASSERTS(thrust_magnitude(1.0f, up, long_vector));
    CHECK_ASSERTS(thrust_magnitude(1.0f, up, bad_nan));
}

int main(void)
{
    test_known_direction();
    test_no_torque_points_along_r();
    test_only_the_length_of_t_matters();
    test_random_torque_is_produced();
    test_limits();
    test_output_may_alias_an_input();
    test_direction_asserts();
    test_magnitude();
    test_magnitude_asserts();

    printf("%d checks, %d failures\n", checks, failures);
    return failures != 0;
}
