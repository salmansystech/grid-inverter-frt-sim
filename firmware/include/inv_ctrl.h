/**
 * @file inv_ctrl.h
 * @brief Grid-following inverter controller with fault ride-through, in C99.
 *
 * Hand-written port of src/control/ctrl_step.m for a microcontroller:
 *   - one call of inv_ctrl_step() per PWM period (10 kHz), e.g. from the
 *     ADC end-of-conversion interrupt;
 *   - all state in a caller-owned struct, no heap, no static variables,
 *     so several instances can run side by side;
 *   - single precision by default (Cortex-M4F/M7 have a single-precision
 *     FPU). Define INV_CTRL_DOUBLE to build in double precision, which the
 *     test bench uses as a reference for the float build.
 *
 * Signal chain: DSOGI positive sequence -> SRF-PLL -> FRT detection ->
 * DC-link PI / reactive reference -> current limiter -> dq current PI with
 * decoupling and voltage feedforward -> delay-compensated inverse Park.
 */
#ifndef INV_CTRL_H
#define INV_CTRL_H

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef INV_CTRL_DOUBLE
typedef double inv_real_t;
#else
typedef float inv_real_t;
#endif

/** Controller parameters. Fill with inv_ctrl_default_params(). */
typedef struct {
    inv_real_t Ts;            /**< control period [s] */
    inv_real_t wn;            /**< nominal grid angular frequency [rad/s] */
    inv_real_t Vpk;           /**< 1 pu voltage: phase peak [V] */
    inv_real_t Ipk;           /**< 1 pu current: phase peak [A] */
    inv_real_t L1;            /**< converter-side filter inductance [H] */
    inv_real_t Vdc_ref;       /**< DC-link voltage reference [V] */
    inv_real_t m_max;         /**< SVPWM linear range, phase peak / Vdc */
    inv_real_t k_sogi;        /**< DSOGI damping gain */
    inv_real_t kp_pll;        /**< PLL proportional gain [rad/s] */
    inv_real_t ki_pll;        /**< PLL integral gain [rad/s^2] */
    inv_real_t dw_max;        /**< PLL frequency deviation clamp [rad/s] */
    inv_real_t pll_frt_scale; /**< PLL bandwidth factor during FRT */
    inv_real_t kp_i;          /**< current PI proportional gain [V/A] */
    inv_real_t ki_i;          /**< current PI integral gain [V/(A s)] */
    inv_real_t kp_dc;         /**< DC-link PI proportional gain [A/V] */
    inv_real_t ki_dc;         /**< DC-link PI integral gain [A/(V s)] */
    inv_real_t i_max;         /**< converter current limit [pu] */
    inv_real_t u_frt_on;      /**< enter FRT below this voltage [pu] */
    inv_real_t u_frt_off;     /**< leave FRT above this voltage [pu] */
    inv_real_t k_frt;         /**< reactive current gain dIq/dU [pu/pu] */
    inv_real_t tau_u;         /**< low-pass on the FRT voltage [s] */
    inv_real_t did_max;       /**< active current rise-rate limit [pu/s] */
} inv_ctrl_params_t;

/** Controller state. Initialise with inv_ctrl_init(). */
typedef struct {
    inv_real_t va, qva;   /**< DSOGI alpha: in-phase and quadrature outputs [V] */
    inv_real_t vb, qvb;   /**< DSOGI beta: in-phase and quadrature outputs [V] */
    inv_real_t theta;     /**< PLL angle [rad], in [0, 2*pi) */
    inv_real_t w;         /**< PLL frequency [rad/s] */
    inv_real_t pll_int;   /**< PLL integrator [rad/s] */
    inv_real_t dc_int;    /**< DC-link PI integrator [A] */
    inv_real_t int_d;     /**< d-axis current PI integrator [V] */
    inv_real_t int_q;     /**< q-axis current PI integrator [V] */
    inv_real_t id_ref;    /**< rate-limited active current reference [pu] */
    inv_real_t u_f;       /**< filtered positive-sequence voltage [pu] */
    bool frt;             /**< true while fault ride-through is active */
} inv_ctrl_state_t;

/** Signals sampled at the start of the control period. */
typedef struct {
    inv_real_t i_ab[2];   /**< converter current, alpha/beta [A] */
    inv_real_t v_ab[2];   /**< PCC voltage, alpha/beta [V] */
    inv_real_t vdc;       /**< DC-link voltage [V] */
} inv_ctrl_meas_t;

/** Operator commands. */
typedef struct {
    inv_real_t q;         /**< reactive power command [var], > 0 = capacitive */
    bool enable;          /**< converter enable */
} inv_ctrl_ref_t;

/** Controller outputs. */
typedef struct {
    inv_real_t m_ab[2];   /**< modulation index for the next PWM period (phase peak / Vdc) */
    inv_real_t theta;     /**< PLL angle used in this period [rad] */
    inv_real_t f;         /**< PLL frequency [Hz] */
    inv_real_t u_pos;     /**< positive-sequence voltage [pu] */
    inv_real_t id, iq;    /**< measured dq current [pu] */
    inv_real_t id_ref;    /**< active current reference [pu] */
    inv_real_t iq_ref;    /**< reactive current reference [pu] */
    bool frt;             /**< fault ride-through active */
} inv_ctrl_out_t;

/**
 * Gains of the 10 kVA, 400 V, 10 kHz design, derived from the plant values
 * the same way as src/params/default_params.m (see docs/CONTROL_DESIGN.md).
 */
void inv_ctrl_default_params(inv_ctrl_params_t *p);

/** Reset the controller: PLL at nominal frequency, all integrators zero. */
void inv_ctrl_init(inv_ctrl_state_t *s, const inv_ctrl_params_t *p);

/**
 * Run one control period. Deterministic, no allocation, no blocking:
 * safe to call from an interrupt service routine.
 */
void inv_ctrl_step(inv_ctrl_state_t *s, const inv_ctrl_meas_t *meas,
                   const inv_ctrl_ref_t *ref, const inv_ctrl_params_t *p,
                   inv_ctrl_out_t *y);

/**
 * Size of each struct in bytes, indexed by enum inv_ctrl_struct. Lets a
 * host binding (the Python test bench) check that its struct layout
 * matches the compiled library.
 */
enum inv_ctrl_struct {
    INV_CTRL_PARAMS = 0,
    INV_CTRL_STATE,
    INV_CTRL_MEAS,
    INV_CTRL_REF,
    INV_CTRL_OUT,
    INV_CTRL_REAL
};
size_t inv_ctrl_sizeof(enum inv_ctrl_struct which);

#ifdef __cplusplus
}
#endif

#endif /* INV_CTRL_H */
