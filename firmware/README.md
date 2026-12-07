# Controller firmware (C99)

`inv_ctrl` is a hand-written C port of the MATLAB controller [`src/control/ctrl_step.m`](../src/control/ctrl_step.m), shaped like microcontroller firmware. The MATLAB file is the design model. This library is the code that would run in the 10 kHz control interrupt.

| File | Contents |
|---|---|
| [`include/inv_ctrl.h`](include/inv_ctrl.h) | Public API: parameter, state, measurement, command and output structs |
| [`src/inv_ctrl.c`](src/inv_ctrl.c) | The controller: DSOGI, SRF-PLL, FRT logic, DC-link PI, current limiter, dq current PI, delay-compensated inverse Park |
| [`tests/test_inv_ctrl.c`](tests/test_inv_ctrl.c) | Open-loop unit tests (no framework, runs under CTest) |
| [`target/cortex_m4f_main.c`](target/cortex_m4f_main.c) | Minimal Cortex-M4F image: how the step is wired into a control ISR |
| [`cmake/arm-none-eabi.cmake`](cmake/arm-none-eabi.cmake) | Toolchain file for the cross build |

Closed-loop testing against the plant model is done by the Python bench in [`../bench`](../bench).

## Design rules

- **ISR-safe:** `inv_ctrl_step()` is one control period. It has no heap, no static or global state, no blocking calls, no loops and no `fmod`, so its run time is bounded.
- **Caller-owned state:** everything lives in `inv_ctrl_state_t`, so the controller can be reset, inspected or instantiated twice. The bench reads the struct directly.
- **Single precision by default:** Cortex-M4F/M7 cores have a single-precision FPU, and double maths would run in software. All literals and maths functions follow `inv_real_t` (`R(0.5)` expands to `0.5f`). `-Wdouble-promotion -Wfloat-conversion` turn any slip into a build error. In CI, the disassembly of `inv_ctrl_step` is also checked for double-precision soft-float calls.
- **Double build for reference:** `-DINV_CTRL_DOUBLE` builds the same source in double precision. The bench runs both and checks that the float build stays within 0.01 pu of the double build.
- **Statement order follows `ctrl_step.m`,** so the two files can be reviewed side by side.

## Usage

```c
#include "inv_ctrl.h"

static inv_ctrl_params_t params;
static inv_ctrl_state_t state;

void control_init(void)
{
    inv_ctrl_default_params(&params);   /* gains of the 10 kVA design */
    inv_ctrl_init(&state, &params);
}

/* ADC end-of-conversion interrupt, triggered by the PWM timer every 100 us */
void ADC_IRQHandler(void)
{
    inv_ctrl_meas_t meas = { .i_ab = {i_alpha, i_beta}, .v_ab = {v_alpha, v_beta}, .vdc = vdc };
    inv_ctrl_ref_t ref = { .q = q_command, .enable = enable };
    inv_ctrl_out_t out;

    inv_ctrl_step(&state, &meas, &ref, &params, &out);
    pwm_set_modulation(out.m_ab[0], out.m_ab[1]);   /* takes effect next period */
}
```

## Build and test (host)

Needs CMake 3.16+ and a C99 compiler (GCC, Clang or MinGW-w64).

```sh
cmake -S firmware -B firmware/build -DINV_CTRL_WERROR=ON
cmake --build firmware/build
ctest --test-dir firmware/build --output-on-failure
```

This builds float and double variants of the library, the unit tests for each, and the shared libraries that the Python bench loads.

## Cross-compile for Cortex-M4F

Needs the [Arm GNU toolchain](https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads) (`arm-none-eabi-gcc`) on the `PATH`.

```sh
cmake -S firmware -B firmware/build-m4f -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake -DINV_CTRL_WERROR=ON
cmake --build firmware/build-m4f          # prints the image size
arm-none-eabi-objdump -d --disassemble=inv_ctrl_step firmware/build-m4f/inv_ctrl_cortex_m4f.elf
```

The target image is a **build and footprint check**. It has no vector table, clock or peripheral set-up, and it hasn't been run on a board. Running the generated code on an MCU (processor-in-the-loop) is on the roadmap in [`docs/FUTURE_WORK.md`](../docs/FUTURE_WORK.md).
