/**
 * @file inv_ctrl.c
 * @brief Grid-following inverter controller with fault ride-through.
 *
 * Port of src/control/ctrl_step.m. The statements follow the MATLAB file in
 * the same order, so the two can be compared line by line; the test bench
 * (bench/) checks the result against the same 11 fault scenarios.
 */
#include "inv_ctrl.h"

#include <math.h>

/* Literals and maths in the precision of inv_real_t, so the float build
 * never promotes to double by accident (checked by -Wdouble-promotion). */
#ifdef INV_CTRL_DOUBLE
#define R(x) x
#define R_SQRT sqrt
#define R_SIN sin
#define R_COS cos
#else
#define R(x) x##f
#define R_SQRT sqrtf
#define R_SIN sinf
#define R_COS cosf
#endif

#define INV_PI R(3.14159265358979323846)
#define TWO_PI (R(2.0) * INV_PI)

static inline inv_real_t min_r(inv_real_t a, inv_real_t b) { return a < b ? a : b; }
static inline inv_real_t max_r(inv_real_t a, inv_real_t b) { return a > b ? a : b; }

/** Clamp x to [-lim, lim]. */
static inline inv_real_t sat(inv_real_t x, inv_real_t lim) { return min_r(max_r(x, -lim), lim); }

void inv_ctrl_default_params(inv_ctrl_params_t *p)
{
    /* Ratings and plant values, as in src/params/default_params.m */
    const inv_real_t Sn = R(10e3);    /* rated apparent power [VA] */
    const inv_real_t Vll = R(400.0);  /* line-to-line voltage [V rms] */
    const inv_real_t fn = R(50.0);    /* nominal frequency [Hz] */
    const inv_real_t Cdc = R(2e-3);   /* DC-link capacitance [F] */

    p->Ts = R(1e-4);
    p->wn = TWO_PI * fn;
    p->Vpk = Vll * R_SQRT(R(2.0) / R(3.0));
    p->Ipk = R(2.0) * Sn / (R(3.0) * p->Vpk);
    p->L1 = R(5e-3);
    p->Vdc_ref = R(750.0);
    p->m_max = R(0.98) / R_SQRT(R(3.0));

    /* DSOGI positive-sequence extraction */
    p->k_sogi = R_SQRT(R(2.0));

    /* SRF-PLL, amplitude-normalised: 2nd-order loop, 20 Hz, zeta 0.707 */
    const inv_real_t wn_pll = TWO_PI * R(20.0);
    p->kp_pll = R(2.0) * R(0.707) * wn_pll;
    p->ki_pll = wn_pll * wn_pll;
    p->dw_max = TWO_PI * R(5.0);
    p->pll_frt_scale = R(0.25);

    /* Current loop: PI on L1 with 500 Hz crossover */
    const inv_real_t alpha_c = TWO_PI * R(500.0);
    p->kp_i = alpha_c * p->L1;
    p->ki_i = p->kp_i * alpha_c / R(10.0);

    /* DC-link voltage loop: plant dVdc/d(id) = G_dc/s, 15 Hz crossover */
    const inv_real_t G_dc = R(1.5) * p->Vpk / (Cdc * p->Vdc_ref);
    const inv_real_t w_dc = TWO_PI * R(15.0);
    p->kp_dc = w_dc / G_dc;
    p->ki_dc = p->kp_dc * w_dc / R(4.0);

    /* Current limit and fault ride-through */
    p->i_max = R(1.1);
    p->u_frt_on = R(0.90);
    p->u_frt_off = R(0.92);
    p->k_frt = R(2.0);
    p->tau_u = R(0.004);
    p->did_max = R(20.0);
}

void inv_ctrl_init(inv_ctrl_state_t *s, const inv_ctrl_params_t *p)
{
    s->va = R(0.0);
    s->qva = R(0.0);
    s->vb = R(0.0);
    s->qvb = R(0.0);
    s->theta = R(0.0);
    s->w = p->wn;
    s->pll_int = R(0.0);
    s->dc_int = R(0.0);
    s->int_d = R(0.0);
    s->int_q = R(0.0);
    s->id_ref = R(0.0);
    s->u_f = R(1.0);
    s->frt = false;
}

void inv_ctrl_step(inv_ctrl_state_t *s, const inv_ctrl_meas_t *meas,
                   const inv_ctrl_ref_t *ref, const inv_ctrl_params_t *c,
                   inv_ctrl_out_t *y)
{
    const inv_real_t Ts = c->Ts;

    /* Positive-sequence voltage: DSOGI, frequency-adaptive (forward Euler) */
    const inv_real_t kw = c->k_sogi * s->w;
    s->va += Ts * (kw * (meas->v_ab[0] - s->va) - s->w * s->qva);
    s->qva += Ts * s->w * s->va;
    s->vb += Ts * (kw * (meas->v_ab[1] - s->vb) - s->w * s->qvb);
    s->qvb += Ts * s->w * s->vb;
    const inv_real_t va_p = R(0.5) * (s->va - s->qvb);
    const inv_real_t vb_p = R(0.5) * (s->qva + s->vb);

    /* SRF-PLL on the positive sequence, amplitude-normalised error */
    const inv_real_t theta = s->theta;
    const inv_real_t cs = R_COS(theta);
    const inv_real_t sn = R_SIN(theta);
    const inv_real_t vd = va_p * cs + vb_p * sn;
    const inv_real_t vq = -va_p * sn + vb_p * cs;
    const inv_real_t vmag = R_SQRT(vd * vd + vq * vq);
    const inv_real_t u_pos = vmag / c->Vpk;
    const inv_real_t e_pll = vq / max_r(vmag, R(0.1) * c->Vpk);
    /* Lower bandwidth during FRT: at low voltage and high current a 20 Hz
     * PLL interacts with a weak grid and loses lock */
    const inv_real_t a = s->frt ? c->pll_frt_scale : R(1.0);
    s->pll_int = sat(s->pll_int + a * a * c->ki_pll * Ts * e_pll, c->dw_max);
    s->w = c->wn + sat(a * c->kp_pll * e_pll + s->pll_int, c->dw_max);

    /* Measurements in the PLL frame */
    const inv_real_t id = meas->i_ab[0] * cs + meas->i_ab[1] * sn;
    const inv_real_t iq = -meas->i_ab[0] * sn + meas->i_ab[1] * cs;
    const inv_real_t vd_ff = meas->v_ab[0] * cs + meas->v_ab[1] * sn;
    const inv_real_t vq_ff = -meas->v_ab[0] * sn + meas->v_ab[1] * cs;

    /* Filtered voltage for the FRT curve, breaks the iq -> voltage -> iq loop */
    s->u_f += Ts / c->tau_u * (u_pos - s->u_f);

    inv_real_t id_ref = R(0.0);
    inv_real_t iq_ref = R(0.0);
    inv_real_t vd_ref;
    inv_real_t vq_ref;

    if (ref->enable) {
        /* Fault ride-through detection with hysteresis */
        if (!s->frt && u_pos < c->u_frt_on) {
            s->frt = true;
        } else if (s->frt && u_pos > c->u_frt_off) {
            s->frt = false;
        }

        /* Current references [pu] */
        inv_real_t id_max;
        if (s->frt) {
            /* Reactive priority: capacitive current proportional to the dip */
            iq_ref = -min_r(c->k_frt * max_r(c->u_frt_on - s->u_f, R(0.0)), c->i_max);
            id_max = R_SQRT(max_r(c->i_max * c->i_max - iq_ref * iq_ref, R(0.0)));
        } else {
            id_max = c->i_max;
        }

        /* DC-link PI -> active current, conditional-integration anti-windup */
        const inv_real_t e_dc = meas->vdc - c->Vdc_ref;
        const inv_real_t dc_int = s->dc_int + c->ki_dc * Ts * e_dc;
        const inv_real_t id_dem = (c->kp_dc * e_dc + dc_int) / c->Ipk;
        const inv_real_t id_cmd = sat(id_dem, id_max);
        if (id_dem >= -id_max && id_dem <= id_max) {
            s->dc_int = dc_int;
        }
        /* Rise-rate limit (active power recovery); decreases pass immediately */
        id_ref = min_r(id_cmd, s->id_ref + c->did_max * Ts);
        s->id_ref = id_ref;

        if (!s->frt) {
            /* Active priority: reactive power command uses the remaining headroom */
            const inv_real_t iq_dem =
                -R(2.0) * ref->q / (R(3.0) * max_r(vd, R(0.1) * c->Vpk)) / c->Ipk;
            iq_ref = sat(iq_dem, R_SQRT(max_r(c->i_max * c->i_max - id_ref * id_ref, R(0.0))));
        }

        /* dq current PI with decoupling and PCC voltage feedforward */
        const inv_real_t ed = id_ref * c->Ipk - id;
        const inv_real_t eq = iq_ref * c->Ipk - iq;
        const inv_real_t wL = s->w * c->L1;
        const inv_real_t int_d = s->int_d + c->ki_i * Ts * ed;
        const inv_real_t int_q = s->int_q + c->ki_i * Ts * eq;
        vd_ref = vd_ff + c->kp_i * ed + int_d - wL * iq;
        vq_ref = vq_ff + c->kp_i * eq + int_q + wL * id;

        /* Voltage limit (SVPWM linear range); integrate only when unsaturated */
        const inv_real_t vmax = c->m_max * max_r(meas->vdc, R(1.0));
        const inv_real_t vref_mag = R_SQRT(vd_ref * vd_ref + vq_ref * vq_ref);
        if (vref_mag > vmax) {
            vd_ref *= vmax / vref_mag;
            vq_ref *= vmax / vref_mag;
        } else {
            s->int_d = int_d;
            s->int_q = int_q;
        }
    } else {
        /* Disabled: follow the PCC voltage so no current flows, reset loops */
        vd_ref = vd_ff;
        vq_ref = vq_ff;
        s->frt = false;
        s->dc_int = R(0.0);
        s->int_d = R(0.0);
        s->int_q = R(0.0);
        s->id_ref = R(0.0);
    }

    /* Inverse Park, rotated forward by the 1.5*Ts PWM + computation delay */
    const inv_real_t th_c = theta + R(1.5) * s->w * Ts;
    const inv_real_t cc = R_COS(th_c);
    const inv_real_t sc = R_SIN(th_c);
    const inv_real_t vdc = max_r(meas->vdc, R(1.0));
    y->m_ab[0] = (vd_ref * cc - vq_ref * sc) / vdc;
    y->m_ab[1] = (vd_ref * sc + vq_ref * cc) / vdc;

    /* The angle advances by under 0.01 rad per period: one wrap is enough
     * and avoids fmod in the interrupt */
    inv_real_t theta_next = theta + s->w * Ts;
    if (theta_next >= TWO_PI) {
        theta_next -= TWO_PI;
    } else if (theta_next < R(0.0)) {
        theta_next += TWO_PI;
    }
    s->theta = theta_next;

    y->theta = theta;
    y->f = s->w / TWO_PI;
    y->u_pos = u_pos;
    y->id = id / c->Ipk;
    y->iq = iq / c->Ipk;
    y->id_ref = id_ref;
    y->iq_ref = iq_ref;
    y->frt = s->frt;
}

size_t inv_ctrl_sizeof(enum inv_ctrl_struct which)
{
    switch (which) {
    case INV_CTRL_PARAMS: return sizeof(inv_ctrl_params_t);
    case INV_CTRL_STATE: return sizeof(inv_ctrl_state_t);
    case INV_CTRL_MEAS: return sizeof(inv_ctrl_meas_t);
    case INV_CTRL_REF: return sizeof(inv_ctrl_ref_t);
    case INV_CTRL_OUT: return sizeof(inv_ctrl_out_t);
    case INV_CTRL_REAL: return sizeof(inv_real_t);
    default: return 0;
    }
}
