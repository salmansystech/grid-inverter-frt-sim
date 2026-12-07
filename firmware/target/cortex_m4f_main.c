/**
 * @file cortex_m4f_main.c
 * @brief Minimal Cortex-M4F image showing how the controller is wired into
 *        a 10 kHz control interrupt.
 *
 * This is a build and footprint check, not a board port: there is no
 * vector table, clock or peripheral setup, and it has not been run on
 * hardware. On a real board (e.g. STM32G4) the ADC end-of-conversion
 * interrupt, triggered by the PWM timer, would call control_isr() and
 * write the result to the timer compare registers.
 */
#include "inv_ctrl.h"

/* Filled by the ADC DMA / read by the PWM update in a real port */
static volatile inv_ctrl_meas_t adc_sample;
static volatile inv_ctrl_ref_t command;
static volatile inv_real_t pwm_modulation[2];

static inv_ctrl_params_t params;
static inv_ctrl_state_t state;

void control_isr(void);

/** One 100 us control period. */
void control_isr(void)
{
    /* Copy the volatile inputs once so the step works on a consistent sample */
    inv_ctrl_meas_t meas;
    meas.i_ab[0] = adc_sample.i_ab[0];
    meas.i_ab[1] = adc_sample.i_ab[1];
    meas.v_ab[0] = adc_sample.v_ab[0];
    meas.v_ab[1] = adc_sample.v_ab[1];
    meas.vdc = adc_sample.vdc;

    inv_ctrl_ref_t ref;
    ref.q = command.q;
    ref.enable = command.enable;

    inv_ctrl_out_t out;
    inv_ctrl_step(&state, &meas, &ref, &params, &out);

    pwm_modulation[0] = out.m_ab[0];
    pwm_modulation[1] = out.m_ab[1];
}

int main(void)
{
    inv_ctrl_default_params(&params);
    inv_ctrl_init(&state, &params);

    for (;;) {
        /* Stand-in for the interrupt firing every PWM period */
        control_isr();
    }
}
