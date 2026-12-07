# Future work

The current version is a validated grid-following inverter with fault ride-through, tested at model level (MIL) and with generated code (SIL). The items below are ordered roughly by how much they add relative to effort. Each one says what to build, why it matters, and how to tell when it's done.

## Near term

### 1. Simulink and Simscape harness
- **What:** a Simulink model with `ctrl_step` inside a *MATLAB Function* block running at 10 kHz, and the plant in Simscape Electrical: an average-value converter first, then IGBT switching with SVPWM.
- **Why:** most industrial teams, including RTDS users who build test benches in Simulink, work in Simulink. It also makes a switching model straightforward to add.
- **Done when:** the Simulink run of `sym_dip_50` matches `run_simulation` within a few percent on every metric.

### 2. Switching model and power quality
- **What:** a switched converter at 10 kHz, dead-time, and THD/TDD of the grid current calculated over whole cycles.
- **Why:** the LCL filter exists because of switching ripple. Showing THD below 5% (in the spirit of IEEE 519) proves the filter design.
- **Done when:** a `thd_pct` metric is added to the test matrix and passes on `steady_state` and `weak_scr3`.

### 3. Active damping of the LCL
- **What:** capacitor-current feedback (or a notch filter) instead of the 4 Ω resistor.
- **Why:** it removes damping losses, and it's the standard industrial solution. It also shows how the resonance frequency moves relative to f_s/6 as the grid changes.
- **Done when:** all scenarios pass with `Rd = 0`, across SCR 2 to 50.

### 4. Sensor and ADC realism
- **What:** ADC quantisation (12-bit), offset and gain errors, anti-aliasing filter delay, and measurement noise.
- **Why:** these are the effects that make controllers that work in simulation fail on hardware.
- **Done when:** the test matrix still passes with realistic sensor errors switched on.

## Medium term

### 5. Dual-sequence current control
- **What:** separate positive- and negative-sequence current controllers (DDSRF or PR in αβ), with negative-sequence reactive current injection during unbalanced faults.
- **Why:** newer grid codes ask for negative-sequence injection. It also reduces the 100 Hz ripple on the DC link and in active power.
- **Done when:** new metrics `i2_neg_pu` (negative-sequence current) and `p_ripple_100hz` are added, with limits, to both asymmetric scenarios.

### 6. Grid-forming control
- **What:** droop control or a virtual synchronous machine (VSM), with virtual impedance for current limiting, compared side by side with the grid-following controller.
- **Why:** this is the main research and industry topic in converter-dominated grids. Grid-forming converters provide inertia and work in very weak or islanded grids, where grid-following control fails.
- **Done when:** the converter rides through an SCR 1.5 scenario and an islanding scenario, and the comparison is written up.

### 7. Impedance-based stability analysis
- **What:** derive or measure (by frequency sweep) the converter output impedance in dq, and check it against the grid impedance using the generalised Nyquist criterion.
- **Why:** it predicts weak-grid instabilities like the PLL issue found in this project, *before* running a time-domain simulation.
- **Done when:** a stability map over SCR and X/R predicts which simulated scenarios oscillate.

### 8. Fault and protection coverage
- **What:** longer and repeated dips, phase-angle jumps during faults, voltage swells (HVRT), RoCoF events, and anti-islanding detection.
- **Why:** this makes the test matrix closer to a full grid-code compliance plan.
- **Done when:** around 25 scenarios run in CI.

## Long term

### 9. Processor-in-the-loop (PIL)
- **What:** run the C controller from `firmware/` on an STM32 (for example a Nucleo-G474, which has a Cortex-M4F and a high-resolution timer for PWM). The Python bench keeps the plant and exchanges samples with the board each period over UART or USB, in place of the ctypes call.
- **Already done:** the controller is cross-compiled for Cortex-M4F in CI (6.4 KB flash, 0.6 KB RAM, no double-precision software maths in the control step). What's missing is the board support (vector table, clocks, ADC/PWM drivers) and a serial link in the bench.
- **Why:** it measures real execution time on the target (DWT cycle counter) and proves the code works with fixed hardware resources.
- **Done when:** the board passes the same 11 scenarios as the host bench, and the worst-case execution time is under 50% of the 100 µs period.

### 10. Fixed-point implementation
- **What:** a Q15/Q31 variant of `firmware/src/inv_ctrl.c` (or `ctrl_step` converted with Fixed-Point Designer), checked against the float build with the same bench comparison used for float vs double.
- **Why:** many control cards (FPGAs, low-cost DSPs) have no FPU.
- **Done when:** the fixed-point controller passes the test matrix.

### 11. Real-time HIL
- **What:** move the plant onto a real-time simulator (OPAL-RT, Typhoon HIL, or RTDS/RSCAD) and run the controller on the MCU from item 9, connected through analogue and PWM I/O.
- **Why:** this is the full industrial validation loop, the setup used in grid-technology labs.
- **Done when:** the same scenarios run in real time with the same pass/fail report.

### 12. Larger systems
- **What:** multiple inverters at one PCC, a STATCOM variant (reactive power only, voltage control mode), and an MMC/HVDC average model.
- **Why:** these scale the methods to the grid-level products that NPI and simulation teams work on.

## Housekeeping

- [ ] Commit selected plots from CI to the README
- [ ] Unit tests for the transforms, the plant discretisation (against an analytical step response) and the FRT curve, using `matlab.unittest`
- [ ] Parameter sweep script (SCR × dip depth × X/R) with a heat-map of pass/fail
- [ ] Code coverage report for `ctrl_step` in CI
