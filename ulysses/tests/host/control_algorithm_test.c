// Host tests for lib/controls/control_algorithm.c. Not part of the firmware build. From the repo
// root:
//
//   cc -std=c11 -Wall -Wextra -Wpedantic -Werror -Iulysses/include
//      ulysses/tests/host/control_algorithm_test.c ulysses/lib/controls/control_algorithm.c
//      -lm -o control_algorithm_test
//   ./control_algorithm_test
//
// The golden rows come from a double precision, line by line transliteration of Hannah's
// control_algorithm.m (version 2). Each row is q(4), q_des(4), omega(3), z, z_des, then the
// expected tau_thr_mag, thrust, servo_x_deg and servo_y_deg. Rows of one case run in order on one
// state, so the persistent variables are covered too.

#include <math.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>

#include "ulysses/lib/assert.h"
#include "ulysses/lib/controls/control_algorithm.h"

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

static const ca_params_t params = {
    .torque_kp = {1.2f, 1.1f, 0.4f},
    .torque_kd = {0.35f, 0.3f, 0.12f},
    .inertia = {{0.02f, 0.001f, 0.0f}, {0.001f, 0.022f, 0.002f}, {0.0f, 0.002f, 0.008f}},
    .lever_arm_m = 0.3f,
    .mass_kg = 2.4f,
    .thrust_kp = 2.0f,
    .thrust_ki = 0.5f,
    .thrust_kd = 0.8f,
};

#define DT_S (0.01f)

typedef struct {
    const char *name;
    int steps;
} golden_case_t;

static const golden_case_t cases[] = {
    {"hover", 5}, {"small_errors", 12}, {"random_large", 10}, {"saturation", 4}, {"tilt_clamp", 3},
};

// clang-format off
static const float golden[][17] = {
    {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f,
     0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f,
     1.0f, 0.0f, 20.0f, -0.0f, -0.0f},
    {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f,
     0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f,
     1.0f, 0.0f, 20.0f, -0.0f, -0.0f},
    {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f,
     0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f,
     1.0f, 0.0f, 20.0f, -0.0f, -0.0f},
    {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f,
     0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f,
     1.0f, 0.0f, 20.0f, -0.0f, -0.0f},
    {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f,
     0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f,
     1.0f, 0.0f, 20.0f, -0.0f, -0.0f},
    {0.99790338f, 0.029962523f, 0.0417060218f, 0.0393916163f, 1.0f, 0.0f,
     0.0f, 0.0f, -0.134311083f, -0.442001075f, 0.00743573319f, 0.0749913169f,
     1.0f, 0.0305604135f, 20.0f, -1.13977124f, -2.14113916f},
    {0.996241385f, 0.0676162212f, 0.0490083336f, 0.0230072174f, 1.0f, 0.0f,
     0.0f, 0.0f, -0.0754808109f, 0.326852125f, -0.376198039f, 0.446477929f,
     1.0f, 0.0635127535f, 1.0f, -15.0f, -2.15667136f},
    {0.992136877f, 0.06111041f, -0.0208331785f, -0.107218995f, 1.0f, 0.0f,
     0.0f, 0.0f, -0.453417319f, 0.358468459f, -0.210390714f, 0.288510167f,
     1.0f, -0.0627671904f, 20.0f, -2.94931976f, 1.6063156f},
    {0.999722513f, 0.0157430773f, -0.00629491901f, 0.0163532045f, 1.0f, 0.0f,
     0.0f, 0.0f, -0.31927362f, 0.0816001637f, 0.138913469f, 0.744795085f,
     1.0f, -0.00363883191f, 1.0f, -15.0f, 7.44554849f},
    {0.994005519f, 0.0653489536f, 0.0272075383f, 0.0833204248f, 1.0f, 0.0f,
     0.0f, 0.0f, -0.0724076943f, -0.18585283f, 0.0855618635f, 0.906368753f,
     1.0f, 0.0588590785f, 1.0f, -15.0f, -15.0f},
    {0.998203333f, 0.0409832095f, 0.0120306995f, -0.0420207612f, 1.0f, 0.0f,
     0.0f, 0.0f, -0.255903489f, 0.0744237103f, 0.0251965038f, 1.75027499f,
     1.0f, -0.0392612319f, 1.0f, -15.0f, 1.09096719f},
    {0.989377053f, -0.0331051031f, 0.136240721f, 0.0384130939f, 1.0f, 0.0f,
     0.0f, 0.0f, 0.25714093f, -0.348015465f, -0.0110368995f, 0.0784145141f,
     1.0f, 0.0329435481f, 20.0f, 1.61032924f, -3.94202469f},
    {0.991083035f, 0.0632150418f, 0.0107235948f, -0.116804455f, 1.0f, 0.0f,
     0.0f, 0.0f, 0.375477812f, -0.186252487f, 0.195295366f, 1.18873975f,
     1.0f, -0.117089075f, 1.0f, -5.49607924f, -15.0f},
    {0.993281967f, -0.0972998527f, 0.0274708793f, 0.0562940885f, 1.0f, 0.0f,
     0.0f, 0.0f, 0.164152205f, -0.439330572f, 0.201492021f, 1.29425771f,
     1.0f, 0.0214377495f, 1.93038516f, 15.0f, -15.0f},
    {0.980339968f, -0.0841994312f, 0.0779269614f, -0.160534703f, 1.0f, 0.0f,
     0.0f, 0.0f, -0.114208558f, 0.168652716f, -0.477437072f, 0.923390573f,
     1.0f, -0.0761835098f, 20.0f, 1.35327029f, -1.34169249f},
    {0.999435248f, 0.0245485351f, 0.0222237443f, 0.00571486159f, 1.0f, 0.0f,
     0.0f, 0.0f, -0.252385166f, -0.109050297f, 0.371421974f, 0.161162602f,
     1.0f, -0.0401015551f, 20.0f, -1.41901526f, -0.776679553f},
    {0.995967327f, -0.0219407644f, -0.0828288277f, -0.0265908237f, 1.0f, 0.0f,
     0.0f, 0.0f, 0.319279838f, 0.36398447f, -0.221578935f, 0.830593034f,
     1.0f, 0.00537934638f, 1.0f, 15.0f, 15.0f},
    {-0.608778598f, 0.747564602f, 0.25627423f, -0.0697087037f, 0.238534317f, 0.477140113f,
     0.0883994099f, 0.841204039f, 0.356494015f, -0.949013523f, -1.98362559f, 0.675786005f,
     0.738507146f, 0.586598317f, 20.0f, -14.3315064f, 8.83305273f},
    {-0.822185587f, -0.364047951f, -0.159822763f, -0.407353206f, -0.424133364f, -0.386383724f,
     0.772354526f, 0.272556404f, 1.11987796f, 1.49805274f, 1.19149248f, 0.569515628f,
     0.797957665f, -0.0990147142f, 20.0f, 1.65345157f, -15.0f},
    {0.769532742f, 0.585661479f, 0.235371691f, 0.0970575033f, 0.224282952f, 0.846170269f,
     -0.259165937f, 0.408076035f, -1.99906687f, -1.39494027f, -1.59414253f, 0.454439688f,
     0.0510017733f, -0.320310935f, 1.0f, 15.0f, -15.0f},
    {0.616306255f, -0.621498625f, 0.287827188f, 0.388666399f, -0.252538849f, 0.359857046f,
     0.643661023f, 0.62644036f, 1.97241089f, -0.136042163f, -0.0646613743f, -0.656461354f,
     0.204375233f, -0.835396264f, 20.0f, 7.61419064f, -3.6313356f},
    {-0.43839145f, 0.666147491f, 0.28686763f, -0.53081769f, 0.964463464f, 0.140948591f,
     -0.219967795f, -0.0394701106f, 0.172689704f, -1.89183003f, 0.112437764f, 2.91400497f,
     1.72665006f, 0.561388569f, 1.0f, 15.0f, -15.0f},
    {-0.261869555f, -0.744898537f, -0.410698276f, 0.455935775f, 0.11123346f, -0.801858228f,
     0.106579479f, -0.577313879f, -1.10783331f, 1.24604499f, 1.9397042f, 2.41051519f,
     1.61215717f, -0.693978804f, 20.0f, -2.681947f, 15.0f},
    {0.335292792f, -0.732347716f, 0.0863092507f, 0.586341437f, -0.176686667f, 0.226128156f,
     0.943219174f, 0.167288578f, -0.963302547f, 0.770087767f, 1.82606031f, 0.788910711f,
     1.8740424f, 0.489375334f, 20.0f, -15.0f, 0.563799303f},
    {0.959395598f, -0.0722433896f, -0.17984189f, 0.204933829f, 0.0620036168f, 0.423183481f,
     0.255601333f, 0.86702898f, 1.60123335f, 1.36174211f, -0.082106295f, 1.61191217f,
     1.59928749f, -0.615523103f, 1.0f, 15.0f, 15.0f},
    {0.554791559f, 0.327061439f, 0.645342937f, -0.410815818f, 0.000479036107f, -0.542795363f,
     0.364640027f, 0.756578228f, -0.669931201f, 1.20329428f, 1.88662916f, 0.58335398f,
     0.802773636f, -0.290694595f, 20.0f, 15.0f, -1.89637574f},
    {0.898521976f, -0.312073614f, 0.14868978f, 0.270480439f, 0.563306854f, 0.78723233f,
     0.0872132323f, -0.235254116f, 1.30604191f, 1.92122377f, 0.629073171f, 0.401630049f,
     1.09732009f, 0.108521963f, 20.0f, 15.0f, 2.66988279f},
    {0.825335615f, 0.0453466563f, 0.0488914585f, 0.560691028f, 1.0f, 0.0f,
     0.0f, 0.0f, 8.0f, -6.0f, 9.0f, -5.0f,
     10.0f, -0.555447178f, 20.0f, 15.0f, -15.0f},
    {0.825335615f, 0.0453466563f, 0.0488914585f, 0.560691028f, 1.0f, 0.0f,
     0.0f, 0.0f, 8.0f, -6.0f, 9.0f, -5.0f,
     10.0f, -0.595326491f, 20.0f, 15.0f, -15.0f},
    {0.825335615f, 0.0453466563f, 0.0488914585f, 0.560691028f, 1.0f, 0.0f,
     0.0f, 0.0f, 8.0f, -6.0f, 9.0f, -5.0f,
     10.0f, -0.595326491f, 20.0f, 15.0f, -15.0f},
    {0.825335615f, 0.0453466563f, 0.0488914585f, 0.560691028f, 1.0f, 0.0f,
     0.0f, 0.0f, 8.0f, -6.0f, 9.0f, -5.0f,
     10.0f, -0.595326491f, 20.0f, 15.0f, -15.0f},
    {0.203858877f, 0.713506068f, 0.662541349f, 0.101929438f, 1.0f, 0.0f,
     0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
     0.5f, 0.0815435504f, 20.0f, -15.0f, -13.9189685f},
    {0.203858877f, 0.713506068f, 0.662541349f, 0.101929438f, 1.0f, 0.0f,
     0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
     0.5f, 0.0869739195f, 20.0f, -15.0f, -14.1276161f},
    {0.203858877f, 0.713506068f, 0.662541349f, 0.101929438f, 1.0f, 0.0f,
     0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
     0.5f, 0.0870530603f, 20.0f, -15.0f, -14.1276161f},
};
// clang-format on

static quaternion_t quat(const float *p)
{
    quaternion_t q = {.q = {p[0], p[1], p[2], p[3]}};
    return q;
}

static void test_golden(void)
{
    int row = 0;
    for (unsigned c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
        ca_state_t state;
        control_algorithm_init(&state);
        for (int s = 0; s < cases[c].steps; s++, row++) {
            const float *g = golden[row];
            ca_output_t out;
            control_algorithm_step(&state, &params, quat(g), quat(g + 4), g + 8, g[11], g[12], DT_S,
                                   &out);
            float tol = 2e-3f;
            if (fabsf(out.tau_thr_mag - g[13]) > tol || fabsf(out.thrust - g[14]) > tol ||
                fabsf(out.servo_x_deg - g[15]) > tol || fabsf(out.servo_y_deg - g[16]) > tol) {
                fprintf(stderr, "case %s step %d: got %g %g %g %g, want %g %g %g %g\n",
                        cases[c].name, s, out.tau_thr_mag, out.thrust, out.servo_x_deg,
                        out.servo_y_deg, g[13], g[14], g[15], g[16]);
            }
            CHECK_NEAR(out.tau_thr_mag, g[13], tol);
            CHECK_NEAR(out.thrust, g[14], tol);
            CHECK_NEAR(out.servo_x_deg, g[15], tol);
            CHECK_NEAR(out.servo_y_deg, g[16], tol);
        }
    }
}

static void test_init(void)
{
    ca_state_t state = {.t_prev = {1.0f, 1.0f, 1.0f},
                        .phi_integral = {1.0f, 2.0f, 3.0f},
                        .z_integral = 5.0f,
                        .z_prev_err = 5.0f};
    control_algorithm_init(&state);
    CHECK(state.phi_integral[0] == 0.0f && state.phi_integral[1] == 0.0f &&
          state.phi_integral[2] == 0.0f);
    CHECK(state.t_prev[0] == 0.0f && state.t_prev[1] == 0.0f && state.t_prev[2] == 1.0f);
    CHECK(state.z_integral == 0.0f && state.z_prev_err == 0.0f);
}

static void test_asserts(void)
{
    ca_state_t state;
    ca_output_t out;
    float w[3] = {0.0f, 0.0f, 0.0f};
    quaternion_t id = {.q = {1.0f, 0.0f, 0.0f, 0.0f}};
    quaternion_t bad = {.q = {NAN, 0.0f, 0.0f, 0.0f}};
    float w_bad[3] = {0.0f, INFINITY, 0.0f};
    control_algorithm_init(&state);

    CHECK_ASSERTS(control_algorithm_init(NULL));
    CHECK_ASSERTS(control_algorithm_step(NULL, &params, id, id, w, 0.0f, 0.0f, DT_S, &out));
    CHECK_ASSERTS(control_algorithm_step(&state, NULL, id, id, w, 0.0f, 0.0f, DT_S, &out));
    CHECK_ASSERTS(control_algorithm_step(&state, &params, id, id, NULL, 0.0f, 0.0f, DT_S, &out));
    CHECK_ASSERTS(control_algorithm_step(&state, &params, id, id, w, 0.0f, 0.0f, DT_S, NULL));
    CHECK_ASSERTS(control_algorithm_step(&state, &params, bad, id, w, 0.0f, 0.0f, DT_S, &out));
    CHECK_ASSERTS(control_algorithm_step(&state, &params, id, bad, w, 0.0f, 0.0f, DT_S, &out));
    CHECK_ASSERTS(control_algorithm_step(&state, &params, id, id, w_bad, 0.0f, 0.0f, DT_S, &out));
    CHECK_ASSERTS(control_algorithm_step(&state, &params, id, id, w, NAN, 0.0f, DT_S, &out));
    CHECK_ASSERTS(control_algorithm_step(&state, &params, id, id, w, 0.0f, 0.0f, 0.0f, &out));
    CHECK_ASSERTS(control_algorithm_step(&state, &params, id, id, w, 0.0f, 0.0f, NAN, &out));

    // A zero quaternion is rejected, and so is one too small to have a norm
    quaternion_t zero = {.q = {0.0f, 0.0f, 0.0f, 0.0f}};
    quaternion_t tiny = {.q = {1e-30f, 0.0f, 0.0f, 0.0f}};
    CHECK_ASSERTS(control_algorithm_step(&state, &params, zero, id, w, 0.0f, 0.0f, DT_S, &out));
    CHECK_ASSERTS(control_algorithm_step(&state, &params, id, zero, w, 0.0f, 0.0f, DT_S, &out));
    CHECK_ASSERTS(control_algorithm_step(&state, &params, tiny, id, w, 0.0f, 0.0f, DT_S, &out));
}

// A NaN or infinity in any parameter must be rejected, not turned into a saturated output
static void test_param_asserts(void)
{
    ca_state_t state;
    ca_output_t out;
    float w[3] = {0.0f, 0.0f, 0.0f};
    quaternion_t id = {.q = {1.0f, 0.0f, 0.0f, 0.0f}};
    control_algorithm_init(&state);

    ca_params_t p = params;
    control_algorithm_step(&state, &p, id, id, w, 0.0f, 0.0f, DT_S, &out);

#define CHECK_PARAM_REJECTED(field, value)                                                    \
    do {                                                                                      \
        p = params;                                                                           \
        p.field = (value);                                                                    \
        CHECK_ASSERTS(control_algorithm_step(&state, &p, id, id, w, 0.0f, 0.0f, DT_S, &out)); \
    } while (0)

    CHECK_PARAM_REJECTED(lever_arm_m, NAN);
    CHECK_PARAM_REJECTED(lever_arm_m, INFINITY);
    CHECK_PARAM_REJECTED(mass_kg, NAN);
    CHECK_PARAM_REJECTED(mass_kg, INFINITY);
    CHECK_PARAM_REJECTED(thrust_kp, NAN);
    CHECK_PARAM_REJECTED(thrust_ki, INFINITY);
    CHECK_PARAM_REJECTED(thrust_kd, NAN);
    for (int i = 0; i < 3; i++) {
        CHECK_PARAM_REJECTED(torque_kp[i], NAN);
        CHECK_PARAM_REJECTED(torque_ki[i], NAN);
        CHECK_PARAM_REJECTED(torque_kd[i], INFINITY);
        for (int j = 0; j < 3; j++) {
            CHECK_PARAM_REJECTED(inertia[i][j], NAN);
        }
    }
#undef CHECK_PARAM_REJECTED

    // Mass must be positive: zero and negative are rejected, a small positive mass is not
    p = params;
    p.mass_kg = 0.0f;
    CHECK_ASSERTS(control_algorithm_step(&state, &p, id, id, w, 0.0f, 0.0f, DT_S, &out));
    p.mass_kg = -1.0f;
    CHECK_ASSERTS(control_algorithm_step(&state, &p, id, id, w, 0.0f, 0.0f, DT_S, &out));
    p.mass_kg = 0.01f;
    control_algorithm_step(&state, &p, id, id, w, 0.0f, 0.0f, DT_S, &out);
    CHECK(isfinite(out.thrust));
}

// The thrust direction kept for the next step must be a unit vector
static void test_thrust_direction_is_unit(void)
{
    ca_state_t state;
    ca_output_t out;
    float w[3] = {0.1f, -0.2f, 0.05f};
    quaternion_t q = {.q = {0.9f, 0.1f, -0.2f, 0.05f}};
    quaternion_t q_des = {.q = {1.0f, 0.0f, 0.0f, 0.0f}};
    control_algorithm_init(&state);
    for (int i = 0; i < 5; i++) {
        control_algorithm_step(&state, &params, q, q_des, w, 0.0f, 0.5f, DT_S, &out);
        float n = state.t_prev[0] * state.t_prev[0] + state.t_prev[1] * state.t_prev[1] +
                  state.t_prev[2] * state.t_prev[2];
        CHECK_NEAR(n, 1.0f, 1e-5f);
        CHECK(fabsf(out.servo_x_deg) <= 15.0f + 1e-4f);
        CHECK(fabsf(out.servo_y_deg) <= 15.0f + 1e-4f);
        CHECK(out.thrust >= 1.0f && out.thrust <= 20.0f);
    }
}

// The thrust axis is +z and the tilt signs are the MATLAB's: a positive theta_x tilts the thrust
// toward +y, a positive theta_y toward -x
static void test_thrust_axis_and_tilt_signs(void)
{
    ca_state_t state;
    ca_output_t out;
    float w[3] = {0.0f, 0.0f, 0.0f};
    quaternion_t id = {.q = {1.0f, 0.0f, 0.0f, 0.0f}};
    control_algorithm_init(&state);
    CHECK(state.t_prev[2] > 0.0f);

    // A small rotation about x and about y gives a gimbal torque about x and about y. Whatever
    // the signs of the servo angles are, the thrust direction must follow the MATLAB tilt rule.
    quaternion_t tilted = {.q = {0.99f, 0.08f, -0.06f, 0.0f}};
    for (int i = 0; i < 3; i++) {
        control_algorithm_step(&state, &params, id, tilted, w, 0.0f, 0.0f, DT_S, &out);
        CHECK(state.t_prev[2] > 0.0f);
        CHECK(out.servo_x_deg * state.t_prev[1] >= 0.0f);
        CHECK(out.servo_y_deg * state.t_prev[0] <= 0.0f);
    }
    CHECK(fabsf(out.servo_x_deg) > 0.1f && fabsf(out.servo_y_deg) > 0.1f);
}

// The integral term of the torque loop: off by default, and when on it accumulates, clamps, and
// subtracts from the torque like the proportional term
static void test_torque_integral(void)
{
    ca_state_t state;
    ca_output_t out;
    float w[3] = {0.0f, 0.0f, 0.0f};
    quaternion_t id = {.q = {1.0f, 0.0f, 0.0f, 0.0f}};
    quaternion_t des = {.q = {cosf(0.1f), 0.0f, 0.0f, sinf(0.1f)}}; // 0.2 rad about z
    float phi_z = 2.0f * sinf(0.1f);

    // Off by default: the test params have no torque_ki, and the integrator stays at 0
    CHECK(params.torque_ki[0] == 0.0f && params.torque_ki[1] == 0.0f &&
          params.torque_ki[2] == 0.0f);
    control_algorithm_init(&state);
    for (int i = 0; i < 20; i++) {
        control_algorithm_step(&state, &params, id, des, w, 0.0f, 0.0f, DT_S, &out);
    }
    CHECK(state.phi_integral[0] == 0.0f && state.phi_integral[1] == 0.0f &&
          state.phi_integral[2] == 0.0f);

    // On for z only: the first step accumulates phi * dt, and the torque drops by ki * integral.
    // The first thrust direction is [0, 0, 1], so tau_thr_mag is the z torque itself.
    ca_params_t on = params;
    on.torque_ki[2] = 0.5f;
    ca_state_t state_off;
    ca_output_t out_off;
    control_algorithm_init(&state);
    control_algorithm_init(&state_off);
    control_algorithm_step(&state, &on, id, des, w, 0.0f, 0.0f, DT_S, &out);
    control_algorithm_step(&state_off, &params, id, des, w, 0.0f, 0.0f, DT_S, &out_off);
    CHECK_NEAR(state.phi_integral[2], phi_z * DT_S, 1e-7f);
    CHECK(state.phi_integral[0] == 0.0f && state.phi_integral[1] == 0.0f);
    CHECK_NEAR(out.tau_thr_mag - out_off.tau_thr_mag, -0.5f * phi_z * DT_S, 1e-6f);

    // The integrator is clamped
    for (int i = 0; i < 2000; i++) {
        control_algorithm_step(&state, &on, id, des, w, 0.0f, 0.0f, DT_S, &out);
    }
    CHECK_NEAR(state.phi_integral[2], CA_TORQUE_INTEGRAL_MAX, 1e-6f);

    // Switching the gain off clears the integrator, so switching it on again starts from 0
    control_algorithm_step(&state, &params, id, des, w, 0.0f, 0.0f, DT_S, &out);
    CHECK(state.phi_integral[2] == 0.0f);
}

int main(void)
{
    test_golden();
    test_init();
    test_asserts();
    test_param_asserts();
    test_thrust_direction_is_unit();
    test_thrust_axis_and_tilt_signs();
    test_torque_integral();
    if (failures != 0) {
        fprintf(stderr, "%d of %d checks failed\n", failures, checks);
        return 1;
    }
    printf("all %d checks passed\n", checks);
    return 0;
}
