/**
 * @file test_inv_ctrl.c
 * @brief Open-loop unit tests of the C controller (no plant model).
 *
 * The controller is fed synthetic grid voltages and its outputs are checked
 * against the design: PLL lock and frequency tracking, FRT hysteresis and
 * reactive current curve, current limit, disabled behaviour and robustness
 * to bad measurements. Closed-loop behaviour is tested by the Python bench.
 *
 * Plain C, no test framework: returns non-zero if any check fails (CTest).
 */
#include "inv_ctrl.h"

#include <math.h>
#include <stdio.h>

static int g_failures;
static int g_checks;

#define CHECK(cond)                                                              \
    do {                                                                         \
        g_checks++;                                                              \
        if (!(cond)) {                                                           \
            g_failures++;                                                        \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);             \
        }                                                                        \
    } while (0)

#define CHECK_NEAR(actual, expected, tol)                                        \
    do {                                                                         \
        double a_ = (double)(actual), e_ = (double)(expected);                   \
        g_checks++;                                                              \
        if (!(fabs(a_ - e_) <= (double)(tol))) {                                 \
            g_failures++;                                                        \
            printf("  FAIL %s:%d: %s = %.6g, expected %.6g +/- %.3g\n",          \
                   __FILE__, __LINE__, #actual, a_, e_, (double)(tol));          \
        }                                                                        \
    } while (0)

#define PI 3.14159265358979323846

/** Test fixture: controller plus a synthetic balanced grid voltage. */
typedef struct {
    inv_ctrl_params_t p;
    inv_ctrl_state_t s;
    inv_ctrl_meas_t m;
    inv_ctrl_ref_t ref;
    inv_ctrl_out_t y;
    double grid_angle; /* [rad] */
    double grid_f;     /* [Hz] */
    double grid_u;     /* positive-sequence magnitude [pu] */
} fixture_t;

static void fixture_init(fixture_t *fx)
{
    inv_ctrl_default_params(&fx->p);
    inv_ctrl_init(&fx->s, &fx->p);
    fx->m.i_ab[0] = 0;
    fx->m.i_ab[1] = 0;
    fx->m.vdc = fx->p.Vdc_ref;
    fx->ref.q = 0;
    fx->ref.enable = false;
    fx->grid_angle = 1.0; /* start away from the PLL's initial angle of 0 */
    fx->grid_f = 50.0;
    fx->grid_u = 1.0;
}

/** Run the controller for a duration [s] against the synthetic grid. */
static void run(fixture_t *fx, double duration)
{
    const long n = lround(duration / (double)fx->p.Ts);
    for (long k = 0; k < n; k++) {
        const double vpk = fx->grid_u * (double)fx->p.Vpk;
        fx->m.v_ab[0] = (inv_real_t)(vpk * cos(fx->grid_angle));
        fx->m.v_ab[1] = (inv_real_t)(vpk * sin(fx->grid_angle));
        inv_ctrl_step(&fx->s, &fx->m, &fx->ref, &fx->p, &fx->y);
        fx->grid_angle = fmod(fx->grid_angle + 2 * PI * fx->grid_f * (double)fx->p.Ts, 2 * PI);
    }
}

/** Angle difference wrapped to (-pi, pi]. */
static double angle_diff(double a, double b)
{
    return atan2(sin(a - b), cos(a - b));
}

static void test_default_params_match_design(void)
{
    inv_ctrl_params_t p;
    inv_ctrl_default_params(&p);

    const double vpk = 400 * sqrt(2.0 / 3.0);
    CHECK_NEAR(p.Vpk, vpk, 1e-3);
    CHECK_NEAR(p.Ipk, 2 * 10e3 / (3 * vpk), 1e-4);
    CHECK_NEAR(p.wn, 2 * PI * 50, 1e-4);
    CHECK_NEAR(p.kp_i, 2 * PI * 500 * 5e-3, 1e-5);
    CHECK_NEAR(p.ki_i, 2 * PI * 500 * 5e-3 * 2 * PI * 500 / 10, 1e-1);
    const double g_dc = 1.5 * vpk / (2e-3 * 750);
    CHECK_NEAR(p.kp_dc, 2 * PI * 15 / g_dc, 1e-6);
    CHECK(p.u_frt_off > p.u_frt_on); /* hysteresis band */
}

/* The forward-Euler DSOGI (same equations as ctrl_step.m) leaves the PLL a
 * small constant phase lead at 50 Hz: 2.25 degrees at Ts = 100 us. The
 * tests check that the lead is small and constant, i.e. the PLL is locked. */
#define PLL_PHASE_LEAD_MAX (3.0 * PI / 180)
#define PLL_PHASE_DRIFT_MAX (0.05 * PI / 180)

static void test_pll_locks_to_grid(void)
{
    fixture_t fx;
    fixture_init(&fx);
    run(&fx, 0.5); /* pull-in from a 1 rad (57 degree) initial error */

    CHECK_NEAR(fx.y.f, 50.0, 0.001);
    CHECK_NEAR(fx.y.u_pos, 1.0, 0.001);
    /* After the last step both angles have advanced to the next period */
    const double err = angle_diff((double)fx.s.theta, fx.grid_angle);
    CHECK(err >= 0.0 && err <= PLL_PHASE_LEAD_MAX);

    run(&fx, 0.1);
    CHECK_NEAR(angle_diff((double)fx.s.theta, fx.grid_angle), err, PLL_PHASE_DRIFT_MAX);
}

static void test_pll_tracks_frequency_step(void)
{
    fixture_t fx;
    fixture_init(&fx);
    run(&fx, 0.5);
    const double err_50 = angle_diff((double)fx.s.theta, fx.grid_angle);

    fx.grid_f = 49.5;
    run(&fx, 0.3);

    /* PI-type PLL: no steady-state frequency error, phase lead unchanged */
    CHECK_NEAR(fx.y.f, 49.5, 0.001);
    CHECK_NEAR(angle_diff((double)fx.s.theta, fx.grid_angle), err_50, 0.1 * PI / 180);
}

static void test_pll_angle_stays_wrapped(void)
{
    fixture_t fx;
    fixture_init(&fx);
    double lo = 1e9, hi = -1e9;
    for (int k = 0; k < 5000; k++) {
        run(&fx, 1e-4);
        lo = fmin(lo, (double)fx.s.theta);
        hi = fmax(hi, (double)fx.s.theta);
    }
    CHECK(lo >= 0.0);
    CHECK(hi < 2 * PI);
}

static void test_disabled_follows_pcc_voltage(void)
{
    fixture_t fx;
    fixture_init(&fx);
    run(&fx, 0.2);

    /* Output voltage equals the PCC voltage, so no current is driven */
    const double m_mag = hypot((double)fx.y.m_ab[0], (double)fx.y.m_ab[1]);
    CHECK_NEAR(m_mag * (double)fx.m.vdc, (double)fx.p.Vpk, 0.01 * (double)fx.p.Vpk);
    CHECK(!fx.y.frt);
    CHECK(fx.s.int_d == 0 && fx.s.int_q == 0 && fx.s.dc_int == 0);
}

static void test_frt_hysteresis(void)
{
    fixture_t fx;
    fixture_init(&fx);
    fx.ref.enable = true;
    run(&fx, 0.2);
    CHECK(!fx.y.frt);

    fx.grid_u = 0.91; /* above the 0.90 entry threshold */
    run(&fx, 0.05);
    CHECK(!fx.y.frt);

    fx.grid_u = 0.85; /* dip: enter FRT */
    run(&fx, 0.05);
    CHECK(fx.y.frt);

    fx.grid_u = 0.91; /* inside the band: stay in FRT */
    run(&fx, 0.05);
    CHECK(fx.y.frt);

    fx.grid_u = 0.95; /* above the 0.92 exit threshold */
    run(&fx, 0.05);
    CHECK(!fx.y.frt);
}

static void test_frt_reactive_current_curve(void)
{
    fixture_t fx;
    fixture_init(&fx);
    fx.ref.enable = true;
    run(&fx, 0.2);

    /* 50 % dip: iq* = -K (0.9 - u) = -0.8 pu, active current gets the rest */
    fx.grid_u = 0.5;
    run(&fx, 0.05);
    CHECK(fx.y.frt);
    CHECK_NEAR(fx.y.iq_ref, -0.8, 0.01);
    CHECK(fabs((double)fx.y.id_ref) <= sqrt(1.1 * 1.1 - 0.8 * 0.8) + 1e-4);

    /* 20 % dip: the curve asks for 1.4 pu, clamped to the 1.1 pu limit */
    fx.grid_u = 0.2;
    run(&fx, 0.05);
    CHECK_NEAR(fx.y.iq_ref, -1.1, 1e-4);
    CHECK_NEAR(fx.y.id_ref, 0.0, 1e-3);
}

static void test_current_reference_never_exceeds_limit(void)
{
    fixture_t fx;
    fixture_init(&fx);
    fx.ref.enable = true;
    run(&fx, 0.2);

    /* DC link far above reference (demands maximum active current) and an
     * excessive reactive power command at the same time */
    fx.m.vdc = 1.1f * fx.p.Vdc_ref;
    fx.ref.q = 1e6f;
    double worst = 0;
    for (int k = 0; k < 2000; k++) {
        run(&fx, 1e-4);
        worst = fmax(worst, hypot((double)fx.y.id_ref, (double)fx.y.iq_ref));
    }
    CHECK(worst <= 1.1 + 1e-4);
    CHECK(worst >= 1.1 - 1e-3); /* and the limit is actually reached */
}

static void test_bad_measurements_give_finite_output(void)
{
    fixture_t fx;
    fixture_init(&fx);
    fx.ref.enable = true;
    run(&fx, 0.1);

    /* Collapsed DC link and dead grid: no division by zero, no NaN */
    fx.m.vdc = 0;
    fx.grid_u = 0;
    run(&fx, 0.05);
    CHECK(isfinite(fx.y.m_ab[0]) && isfinite(fx.y.m_ab[1]));
    CHECK(isfinite(fx.y.f) && isfinite(fx.s.theta));
    CHECK(fx.y.f >= 45.0 - 1e-3 && fx.y.f <= 55.0 + 1e-3); /* frequency clamp */
}

int main(void)
{
    struct {
        const char *name;
        void (*fn)(void);
    } tests[] = {
        {"default_params_match_design", test_default_params_match_design},
        {"pll_locks_to_grid", test_pll_locks_to_grid},
        {"pll_tracks_frequency_step", test_pll_tracks_frequency_step},
        {"pll_angle_stays_wrapped", test_pll_angle_stays_wrapped},
        {"disabled_follows_pcc_voltage", test_disabled_follows_pcc_voltage},
        {"frt_hysteresis", test_frt_hysteresis},
        {"frt_reactive_current_curve", test_frt_reactive_current_curve},
        {"current_reference_never_exceeds_limit", test_current_reference_never_exceeds_limit},
        {"bad_measurements_give_finite_output", test_bad_measurements_give_finite_output},
    };
    const int n = (int)(sizeof tests / sizeof tests[0]);

    printf("inv_ctrl unit tests (%s precision)\n",
           sizeof(inv_real_t) == sizeof(float) ? "single" : "double");
    for (int i = 0; i < n; i++) {
        const int before = g_failures;
        tests[i].fn();
        printf("%s %s\n", g_failures == before ? "PASS" : "FAIL", tests[i].name);
    }
    printf("%d checks, %d failed\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
