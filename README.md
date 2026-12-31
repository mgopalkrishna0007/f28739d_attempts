# Repetitive-control shunt active power filter: processor-in-the-loop implementation on the TI TMS320F28379D

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

Open-source processor-in-the-loop (PIL) implementation of a three-phase shunt active power
filter (SAPF) with a repetitive current controller (RC), for the Texas Instruments
**LAUNCHXL-F28379D** LaunchPad (TMS320F28379D, C28x CPU1 at 200 MHz).

The complete control chain runs in the 10 kHz PWM interrupt of the microcontroller:

- phase-locked loop (PLL) and unit-vector template,
- DC-link voltage filter and PI regulator with clamping anti-windup,
- grid-current reference generation (indirect control),
- plug-in repetitive current controller with PCC-voltage feed-forward,
- symmetric space-vector modulation.

In the same interrupt, a **switched model of the power circuit** is integrated in 20 steps of
5 µs: the grid with its line impedance, the diode-rectifier load with its commutation overlap,
the coupling inductors, the two-level IGBT bridge with the exact PWM switching instants, and the
DC-link capacitor. The board therefore runs the whole SAPF on its own; Code Composer Studio
(CCS) only reads and changes variables while the processor runs.

Results read from the board in steady state at a DC-link reference of 900 V:

| quantity | value on the TMS320F28379D |
|---|---|
| load-current THD | 29.9 % |
| grid-current THD, phases a / b / c | 2.92 / 3.18 / 2.91 % |
| grid power factor | 0.9987 |
| PLL frequency | 50.0008 – 50.0009 Hz |
| voltage-regulator output I<sub>m</sub> | 14.12 A |
| interrupt time (controller + 20 circuit sub-steps + logging) | 99.3 – 99.5 µs of 100 µs |

---

## Contents

```
README.md                         this file
LICENSE                           MIT licence (TI device-support files: BSD-3-Clause, see below)
docs/images/                      figures used in this README (screenshots taken from the board)
pll_rc_sapf/
  PLL_RC_SAPF.projectspec         CCS project (import this file)
  main.c                          board layer: clock, PIE, ePWM1-3, DAC, 10 kHz interrupt,
                                  background loop, run-time commands
  sapf_rc.h, sapf_rc.c            PIL implementation code: controller blocks, switched
                                  power-circuit model, THD/PF meter, scope and trend buffers
  2837xD_RAM_lnk_cpu1_sapf.cmd    linker command file (program and data in RAM)
  device/                         TI C2000Ware device-support files used by the project
  targetConfigs/                  target configuration (on-board isolated XDS100v2 probe)
```

---

## Control scheme

![control scheme](docs/images/control_scheme.png)

The DC-link voltage is filtered (first order, ω<sub>c</sub> = 100π rad/s) and regulated by a PI
controller whose output I<sub>m</sub> is the amplitude of the grid-current reference. A
synchronous-frame PLL gives the angle θ of the PCC voltage and the unit vectors
U<sub>abc</sub> = [sin θ, sin(θ − 2π/3), sin(θ + 2π/3)]. The grid-current reference is
i\*<sub>abc</sub> = I<sub>m</sub> U<sub>abc</sub>; the error e = i\* − i<sub>g</sub> drives the
repetitive controller, whose output plus the PCC voltage is applied by space-vector modulation.
Because the grid current, not the filter current, is controlled, the load harmonics never have to
be computed: the filter supplies i<sub>L</sub> − i<sub>g</sub>.

### Repetitive controller

![repetitive controller](docs/images/rc_structure.png)

With N = f<sub>s</sub>/f<sub>0</sub> = 200 samples per fundamental period, the controller is

$$
C(z)=\frac{k_r\,K_r(z)\,Q(z)\,z^{-N+l}}{1-Q(z)\,z^{-N}},\qquad
Q(z)=0.25z+0.5+0.25z^{-1},\qquad
K_r(z)=20.105-20.095\,z^{-1}.
$$

K<sub>r</sub>(z) is the trapezoidal inverse of the 2.01 mH coupling path, the lead l = 2 cancels
the two-sample delay of regular-sampled PWM (computation delay plus zero-order hold), and
k<sub>r</sub> = −0.7 sets the learning gain and the sign of the feedback. The two delays share one
ring buffer of N samples per phase, so each sample costs two reads and one write. The harmonic
attenuation of the loop is the sensitivity

$$
S(z)=\frac{1-Q z^{-N}}{1-Q z^{-N}\left[1-k_r z^{l}K_r(z)G(z)\right]},
$$

with notches at every multiple of 50 Hz (−41 dB at the 5th harmonic, −28 dB at the 11th).

---

## What runs when

ePWM1 counts up and down with a period of 100 µs (TBCLK = 100 MHz, TBPRD = 5000) and interrupts
at every counter zero, the centre of the zero vector, where the sampled currents are free of
switching ripple. The compare registers are shadow-loaded at the next zero, so a duty cycle
computed from the samples at t<sub>k</sub> is applied from t<sub>k+1</sub>.

| task | period | where |
|---|---|---|
| LPF, PI, PLL, reference, RC, SVM | 100 µs | `sapf_step()`, called by `epwm1_isr()` |
| power-circuit model, PWM gates | 5 µs (20 per interrupt) | `sapf_step()` |
| scope buffers (one 50 Hz period, 1000 points) | 20 µs | `sapf_step()` |
| trend buffers (20 s, 2000 points) | 10 ms | `sapf_trend_sample()` / `sapf_trend_update()` |
| THD (harmonics 2–50), rms, power factor | 20 ms | background loop, `sapf_meter_update()` |

Interrupt service routine (`main.c`, `sapf_rc.c`):

1. read the DC-link reference of the step profile at the present time;
2. sample v<sub>pcc</sub>, i<sub>g</sub>, i<sub>L</sub>, i<sub>f</sub>, V<sub>dc</sub>;
3. LPF and PI → I<sub>m</sub> (limits 0–30 A, clamping anti-windup);
4. PLL → θ, U<sub>abc</sub> (TMU `__sinpuf32` / `__cospuf32`);
5. reference and error, repetitive controller (ring buffer, q, K<sub>r</sub>, k<sub>r</sub>);
6. add v<sub>pcc</sub>, normalise by V<sub>dc</sub>/2, add the min–max zero sequence → duty cycles;
7. advance the power-circuit model by 20 × 5 µs and write the logs;
8. write CMPA of ePWM1–3 and the DACs, measure the interrupt time, acknowledge.

---

## Parameters (default preset `SAPF_PRESET_TUNED`)

| item | value |
|---|---|
| grid | 311 V peak phase voltage, 50 Hz; line 10 mΩ, 10 µH |
| load | three-phase diode rectifier, 40 Ω DC resistance |
| coupling inductor, switch resistance | 2 mH, 1 mΩ |
| DC link | 3400 µF, initial voltage 900 V |
| sampling and switching frequency | 10 kHz (symmetric SVM, exact switching instants) |
| circuit integration step | 5 µs |
| RC | N = 200, l = 2, q = [0.25 0.5 0.25], K<sub>r</sub> = 20.105 − 20.095 z<sup>−1</sup>, k<sub>r</sub> = −0.7, enabled from t = 0 |
| DC-link PI | K<sub>p</sub> = 0.1, K<sub>i</sub> = 1.0, limits 0–30 A, initial output 14 A, every 100 µs |
| DC-link filter | first order, 100π rad/s, initial state = initial V<sub>dc</sub> |
| PLL | K<sub>p</sub> = 0.2, K<sub>i</sub> = 0.8 (per unit of 2π·50 rad/s), every 100 µs |
| DC-link reference profile | 900 V (3 s), 1000 V (3 s), 800 V (2 s), 700 V (3 s), 1100 V (3 s), then 900 V |

`SAPF_PRESET_SLX` holds the parameters of the original Simulink model (PI 5/10, initial
V<sub>dc</sub> 750 V, filter from 0 V, PI and PLL every 5 µs, switching instants on the 5 µs solver
grid, RC enabled at 0.1 s). It is kept for comparison with that model; with these parameters the
DC-link loop is in a limit cycle. Every field of `SapfParams` can be changed from CCS at run time.

---

## Getting started

Requirements: Code Composer Studio 20 or later (CCS 12 also works), C2000Ware 6.00, a
LAUNCHXL-F28379D connected by USB.

1. Clone the repository.
2. Open `pll_rc_sapf/PLL_RC_SAPF.projectspec` in a text editor and check `C2000WARE_ROOT`
   (default `C:\ti\c2000\C2000Ware_6_00_00_00`). Only the device header include folders are taken
   from C2000Ware; the device-support sources are in `pll_rc_sapf/device/`.
3. In CCS: **File > Import Projects**, select `PLL_RC_SAPF.projectspec`. The project is
   `PLL_RC_SAPF_F28379D` (configuration `CPU1_RAM`). Its sources are linked to the repository.
4. **Build Project** (0 errors expected).
5. **Debug** with the target configuration `LAUNCHXL_F28379D_XDS100v2.ccxml`, select C28xx_CPU1
   if asked, then **Resume** (F8).
6. Watch `isr_us` / `isr_us_max`. If the interrupt takes longer than 100 µs, the simulated time
   runs slower than the wall clock; the results are unchanged because the circuit advances in
   fixed steps of simulated time.

### Expressions to watch (continuous refresh)

| expression | unit | meaning |
|---|---|---|
| `sapf.t` | s | simulated time since the (re)start |
| `sapf.vdc_ref_now` | V | DC-link reference in use |
| `sapf.smp_Vdc`, `sapf.vdc_f` | V | DC-link voltage (sampled) and after the filter |
| `sapf.Im` | A | voltage-regulator output (peak of the grid-current reference) |
| `sapf.thd_ig[0..2]`, `sapf.thd_il` | % | THD of the grid currents and of the load current, last cycle |
| `sapf.pf_grid` | – | grid power factor, phase a |
| `sapf.pll_f` | Hz | PLL frequency |
| `sapf.n_duty_sat` | – | carrier periods with over-modulation |
| `isr_us`, `isr_us_max` | µs | interrupt execution time |

![expressions window](docs/images/ccs_expressions.png)

Note: CCS reads a 32-bit `float` as two 16-bit words. A value that changes between the two reads
can be shown wrongly for one refresh (for example 903.99 V instead of 899.99 V when the filtered
V<sub>dc</sub> crosses 900 V).

### Graphs (View > Graph > Time, DSP data type 32-bit floating point)

| graph | start addresses | buffer size | sampling rate |
|---|---|---|---|
| grid currents | `scope_ig_a`, `scope_ig_b`, `scope_ig_c` | 1000 | 50000 Hz |
| filter currents | `scope_if_a`, `scope_if_b`, `scope_if_c` | 1000 | 50000 Hz |
| load currents | `scope_il_a`, `scope_il_b`, `scope_il_c` | 1000 | 50000 Hz |
| PCC voltages | `scope_vpcc_a`, `scope_vpcc_b`, `scope_vpcc_c` | 1000 | 50000 Hz |
| DC-link tracking | `trend_vdc`, `trend_vref` | 2000 | 100 Hz |
| regulator output, THD | `trend_im`, `trend_thd` | 2000 | 100 Hz |

The scope buffers capture one fundamental period starting at the same phase every cycle, so the
waveform stands still; `scope.dec` sets the point spacing (4 → 20 µs, 1 → 5 µs).
The trend buffers fill for 20 s and then scroll. Turn on continuous refresh in the graph toolbar.

| grid currents | filter currents |
|---|---|
| ![grid currents](docs/images/ccs_grid_currents.png) | ![filter currents](docs/images/ccs_filter_currents.png) |
| **load currents** | **DC-link voltage and reference (trend)** |
| ![load currents](docs/images/ccs_load_currents.png) | ![DC-link trend](docs/images/ccs_vdc_trend.png) |

### Run-time commands (write in the Expressions window)

| write | effect |
|---|---|
| `restart = 1` | restart from t = 0 with the preset in `preset` |
| `preset = 0` or `1`, then `restart = 1` | Simulink-model parameters / default parameters |
| `restart = 2` | restart from t = 0 and keep your edits in `sapf_p` |
| `pause = 1` / `pause = 0` | freeze / continue the simulation and all graphs |
| `sapf_p.vref_profile = 0`, then `sapf_p.Vdc_ref = 1000` | constant DC-link reference set by hand |
| `step_Rload = 20` | load step to 20 Ω (twice the load) |
| `sapf_p.Ki_vdc = 0.3` | smaller overshoot on the DC-link reference steps |

The duty cycles also drive ePWM1–3 (GPIO0–5; A = upper switch, B = complement), and DAC-A /
DAC-B output i<sub>g,a</sub> and i<sub>L,a</sub> (±30 A over the DAC range) for an oscilloscope.

---

## Moving from PIL to a real converter

Only the measurement source changes. In `sapf_step()`, the samples `smp_vpcc`, `smp_ig`,
`smp_il`, `smp_iff` and `smp_Vdc` are taken from the simulated circuit, and the circuit is advanced
by `plant_advance()`. On hardware, read these quantities from the ADCs (triggered by the ePWM at
the counter zero), remove the circuit integration, and add the protections the converter needs
(over-current and over-voltage trips, dead time in the ePWM action qualifiers, start-up
sequencing). The controller blocks are unchanged.

---

## Memory and timing

- State and parameters: `sapf_state` section in RAMGS0–3.
- Scope and trend buffers: 12 × 1000 + 4 × 2000 single-precision values (80 kB) in RAMGS4–15.
- RC delay lines: static 256 × 3 array (N = 200 used), so N can be changed for other grid or
  sampling frequencies.
- Measured interrupt time: 99.3–99.5 µs (maximum 100 µs) including the 20 circuit sub-steps and
  the logging. The controller alone was not timed separately.

---

## Citation

If you use this code, please cite the accompanying paper (details will be added after
publication):

M Gopal Krishna, Kunal Kulshrestha and Mukhtiar Singh, Department of Electrical Engineering,
Delhi Technological University, "Open-source processor-in-the-loop implementation of a
repetitive-control shunt active power filter on a TI C2000 microcontroller".

---

## Licence

The code in this repository is released under the [MIT licence](LICENSE).

The files in `pll_rc_sapf/device/` are TI C2000Ware device-support files, Copyright © Texas
Instruments Incorporated, distributed unchanged under their original BSD-3-Clause licence (see the
header of each file).
