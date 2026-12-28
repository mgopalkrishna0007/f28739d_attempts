# PLL + repetitive control SAPF on the F28379D (C version of `PLL_RC.slx`)

This folder is a second CCS project. It contains the controller of `PLL_RC.slx` written in C:

- the PLL
- the DC-link PI
- the unit-vector reference
- the repetitive controller (RC)
- the SVM modulator

It also contains a **switched** model of the power circuit:

- the IGBT bridge switches every PWM period, so the 10 kHz current ripple is simulated;
- the diode rectifier commutates with the overlap caused by the 10 µH line;
- the DC link is charged by the real switch currents.

The **whole SAPF runs on the LaunchPad** (processor-in-the-loop). Every 100 µs the board samples the simulated circuit, runs the controller, and simulates the next 100 µs of the circuit in 20 steps of 5 µs. CCS only reads the results.

```
pll_rc_sapf/
  sapf_rc.h, sapf_rc.c     controller + switched power circuit (plain C, float only)
  main.c                   board: 10 kHz ePWM interrupt, CCS graph buffers, commands
  PLL_RC_SAPF.projectspec  CCS import file
  2837xD_RAM_lnk_cpu1_sapf.cmd   linker file (program in RAM)
  pc_sim/                  the same C code on a PC: figures + validation
  docs/figures/            report figures (white background, Simulink layout)
  docs/validation/         C code vs an independent switched simulation
  model/                   PLL_RC.slx and PLL_RC_standalone_v2.m, for reference
```

The TI device-support files are shared with the first project (`../src`).

---

## 1. Run it on the board

1. **Get the files.** Pull `develop_gopal_TI`. `C2000WARE_ROOT` in `PLL_RC_SAPF.projectspec` is already set to `C:\ti\c2000\C2000Ware_6_00_00_00`.
2. **Import (only the first time).** Use **File > Import Projects** and choose `PLL_RC_SAPF.projectspec`. The project is called **`PLL_RC_SAPF_F28379D`**. If you imported it before, you don't need to import it again: its source files are linked to the repository, so after the pull a rebuild picks up the new code.
3. **Build.** Right-click the project and choose **Build Project**. It should finish with 0 errors.
4. **Debug.** Select `PLL_RC_SAPF_F28379D` in the Debug panel dropdown and press the green arrow. Pick C28xx_CPU1 if asked, then press **Resume** (F8).
5. **Check it runs in real time.** Look at `isr_us` and `isr_us_max`, the interrupt execution time. They must stay below 100 µs. If they don't, the simulated time runs slower than the wall clock. The results are still correct, only slower.

The default is the **tuned preset with the Vdc step profile**: 900 V for 3 s, then 1000 V for 3 s, 800 V for 2 s, 700 V for 3 s, 1100 V for 3 s, and back to 900 V. After 17 s the reference stays at 900 V. `restart = 1` runs the profile again.

### 1.1 Watch these (Expressions window, continuous refresh)

| expression | unit | meaning | tuned preset, steady state |
|---|---|---|---|
| `sapf.t` | s | simulated time since the (re)start | counts up 1 s per second |
| `sapf.vdc_ref_now` | V | DC-link reference in use (profile or `sapf_p.Vdc_ref`) | 900 → 1000 → 800 → 700 → 1100 → 900 |
| `sapf.smp_Vdc` | V | DC-link voltage, sampled every 100 µs | follows the reference |
| `sapf.vdc_f` | V | Vdc after the 50 Hz LPF (what the PI sees) | |
| `sapf.Im` | A | voltage-regulator output = peak of the grid-current reference | 14.1 |
| `sapf.thd_ig[0]`, `[1]`, `[2]` | % | THD of the grid current, phase a/b/c, harmonics 2..50, last cycle | 2.9 – 3.2 |
| `sapf.thd_il` | % | THD of the load current, phase a | 29.9 |
| `sapf.ig_rms[0]`, `sapf.il_rms` | A | rms grid / load current, phase a | 10.0 / 10.4 |
| `sapf.pf_grid` | – | power factor seen by the grid, phase a | 0.999 |
| `sapf.pll_f` | Hz | PLL frequency | 50.00 |
| `sapf.idc` | A | rectifier DC current | 12.9 |
| `sapf.n_duty_sat` | – | carrier periods with over-modulation | 0 |
| `sapf.cycles` | – | 20 ms cycles analysed (THD updates) | counts up 50/s |
| `isr_us`, `isr_us_max` | µs | execution time of the 10 kHz interrupt | must stay < 100 |
| `scope.captures`, `trend.n` | – | scope captures done, trend points written | |

### 1.2 Graphs (View > Graph > Time)

For every graph:

- **DSP data type:** 32-bit floating point.
- **Capacity and Acquisition Buffer Size:** the number in the table.
- **Sampling rate:** the value in the table.
- Add the three phases as three start addresses in one graph.
- Turn on **continuous refresh** in the graph toolbar.

| graph | start addresses | capacity | sampling rate | what you see |
|---|---|---|---|---|
| grid currents | `scope_ig_a`, `scope_ig_b`, `scope_ig_c` | 1000 | 50000 Hz | one 50 Hz cycle with the 10 kHz switching ripple (Simulink "I grid") |
| filter currents | `scope_if_a`, `scope_if_b`, `scope_if_c` | 1000 | 50000 Hz | inverter current, PCC → inverter (Simulink "If") |
| load currents | `scope_il_a`, `scope_il_b`, `scope_il_c` | 1000 | 50000 Hz | rectifier current (Simulink "Iload") |
| PCC voltages | `scope_vpcc_a`, `scope_vpcc_b`, `scope_vpcc_c` | 1000 | 50000 Hz | Simulink "V_grid" / "Vload" / "Vf" (same node) |
| Vdc tracking | `trend_vdc`, `trend_vref` | 2000 | 100 Hz | last 20 s of Vdc and its reference |
| Im | `trend_im` | 2000 | 100 Hz | last 20 s of the regulator output |
| THD | `trend_thd` | 2000 | 100 Hz | last 20 s of the grid-current THD (phase a) |

**Why the graphs now move.**

- **Scope buffers:** a new capture starts at every grid cycle (every 20 ms) and always begins at the start of the cycle, so the waveform stands still on the screen and changes as the system changes.
- **Trend buffers:** they fill for 20 s and then scroll, with the newest point on the right. If you change `sapf_p.Vdc_ref`, you see Vdc move in `trend_vdc` within a refresh or two.

The CCS x-axis is in samples:

- scope: sample × 20 µs;
- trend: sample × 10 ms.

![what the CCS graphs show](docs/figures/ccs_graph_buffers_preview.png)

**Screenshots for the report.**

- Set `pause = 1` to freeze everything, so nothing changes while you capture. Set `pause = 0` to continue.
- To capture the whole step profile, pause between t = 17 s and t = 20 s, while the full profile is on screen.
- For one frozen scope capture: set `scope.single = 1`, then `scope.arm = 1`. The scope records the next full cycle and holds it.
- For a closer look at the ripple, set `scope.dec = 1`. Points are then 5 µs apart (sampling rate 200000 Hz), and 1000 points cover 5 ms. `scope.dec = 2` gives 10 µs, 100000 Hz, 10 ms.
- For a white background, switch CCS to a light colour theme (File > Preferences > Color Theme). The camera icon in the graph toolbar saves the graph as an image.

### 1.3 Commands (type a value in the Expressions window)

| write | effect |
|---|---|
| `preset = 0` then `restart = 1` | restart with the **exact SLX values** (reproduces the report, chapter 6) |
| `preset = 1` then `restart = 1` | restart with the **tuned preset** (default) |
| `restart = 2` | restart from t = 0 and keep your edits in `sapf_p` |
| `pause = 1` / `pause = 0` | freeze / continue the simulation and all graphs |
| `sapf_p.vref_profile = 0` then `sapf_p.Vdc_ref = 1000` | constant reference that you set by hand, applied immediately |
| `sapf_p.vref_val[1] = 950`, `sapf_p.vref_dur[1] = 2` | change one step of the profile (then `restart = 2`) |
| `step_Rload = 20` | load step to 20 Ω (twice the load) |
| `sapf_p.Ki_vdc = 0.3` | less overshoot on the Vdc steps (see section 4) |
| `sapf_p.rc_modified = 1` then `restart = 2` | modified RC with squared sensitivity (1.1 % THD) |
| `sapf_p.krc = -0.5` | RC gain; any `sapf_p.` field can be changed the same way |

The duty cycles also drive ePWM1-3 (GPIO0-5, A = upper switch, B = complement). DAC A and DAC B show `ig_a` and `il_a` (±30 A over the DAC range) for an oscilloscope.

---

## 2. Sampling times and rates: what is used and why

### 2.1 What runs when

| what | rate | where it runs |
|---|---|---|
| sampling of ig, vpcc, Vdc (the "ADC") | 10 kHz, once per carrier period | at the counter valley = middle of the zero vector |
| PWM duty update | 10 kHz | computed in the interrupt, takes effect in the next carrier period |
| repetitive controller | 10 kHz (Ts = 100 µs) | interrupt |
| PLL | 10 kHz (tuned) / 5 µs (SLX preset) | interrupt |
| Vdc LPF + PI | 10 kHz (tuned) / 5 µs (SLX preset) | interrupt |
| THD / rms / PF | once per 20 ms cycle | background loop |
| power circuit (not part of the controller) | 5 µs (20 steps per period) | interrupt, after the controller |

### 2.2 Why this is correct, and how it is normally done

1. **One sample and one duty update per carrier period, synchronised with the PWM.**
   - A centre-aligned PWM takes one new compare value per period. The shadow register loads it at the counter valley.
   - The ADC is triggered at the same instant: on C2000, an ePWM start-of-conversion at CTR = 0. That instant is the middle of the zero vector, where the switching ripple crosses its average. So the sample equals the period-average current, and no anti-aliasing filter is needed.
   - This "synchronous sampling, single update" scheme is the standard for inverter current control, and it is what TI's C2000 inverter and PFC reference designs do.
   - Running any controller block faster than 10 kHz would have no effect on the inverter.
2. **The RC needs N = fs / f0 to be an integer.** With fs = 10 kHz and f0 = 50 Hz, N = 200. Delay1 = 197, Delay2 = 2 and the FIR delay of 1 add up to exactly one grid period.
3. **The one-period computation delay is real, and l = 2 accounts for it.** The duty computed from the sample at t_k can only act from t_k + Ts. The plant adds another sample of delay, giving l = 2.
4. **PLL at 10 kHz.**
   - Its angle is needed at every control sample, for the unit vector, and nowhere else.
   - Its bandwidth (about 10 Hz with Kp_LF = 0.2, Ki_LF = 0.8) is tiny compared with fs/2 = 5 kHz. The forward-Euler error is negligible (ω·Ts ≈ 0.006 at 10 Hz).
   - TI's software PLL library (SPLL) is also called once per control interrupt.
5. **DC-link LPF + PI at 10 kHz.**
   - The voltage loop has about 2.5 Hz bandwidth, so 10 kHz oversamples it about 4000 times.
   - Many designs run this loop slower (1–2 kHz, or once per grid cycle) to save CPU time. That would also be valid here. Running it in the same interrupt keeps one rate for the whole controller.
   - It also avoids a single-precision problem of the 5 µs rate. At 5 µs the LPF step factor is 0.0016, so changes under about 0.02 V at 900 V are lost to rounding in `float`; at 100 µs the limit is 0.001 V. The block test shows this.
6. **The power circuit uses 5 µs**, like the powergui of your SLX. This is not a controller rate; it only has to resolve the switching ripple. 20 points per period is enough, and the switching instants inside each step are exact. The ePWM of the F28379D has 10 ns resolution, so on hardware the pulse widths are not rounded either.

### 2.3 Why the SLX preset keeps 5 µs

In `PLL_RC.slx`:

- the PI has sample time −1 (inherited), so it runs at the 5 µs solver step;
- the PLL has Ts = 5e-6;
- the PWM Generator samples at Ts = 5e-6.

That is a simulation artefact, because a DSP that samples at 10 kHz cannot run them faster. The SLX preset keeps it anyway (`ctrl_at_h = 1`, `pwm_exact = 0`), so that the CCS output can be compared one-to-one with your Simulink figures.

**The PWM resolution matters a lot.** With gates that change only every 5 µs, pulse widths come in 10 µs steps (10 % of the duty cycle). The RC cannot work with that, even with a good DC-link PI:

| tuned preset, only the PWM changed | grid THD |
|---|---|
| exact switching instants (`pwm_exact = 1`, as the ePWM) | 2.9 – 3.2 % |
| gates every 0.5 µs | 8 – 13 % |
| gates every 1 µs | 15 – 22 % |
| gates every 5 µs (your SLX) | 36 – 61 % |

The independent switched reference agrees: 58 % (reference) vs 63 % (C) for the 5 µs case.

**To make Simulink match the tuned preset**, change in `PLL_RC.slx`:

- PI Controller: P = 0.1, I = 1, initial condition 14, sample time 1e-4.
- PLL: Ts = 1e-4.
- DC LINK Capacitor: initial voltage 900 V.
- Step1: time 0.
- The PWM switching instants: run the power stage with exact switching instants. For example, use a continuous (variable-step) power circuit with natural-sampling PWM, or a much smaller powergui/PWM sample time.
- The LPF: give it a 900 V initial state. The Analog Filter Design block has no initial condition; a State-Space block (A = −100π, B = 100π, C = 1, initial state 900) does the same filtering and has one.

---

## 3. The two presets

`sapf_params_preset()` in `sapf_rc.c` holds both. Every value is commented with the SLX block it comes from.

| | **SLX** (`preset = 0`) | **tuned** (`preset = 1`, default) |
|---|---|---|
| Vdc PI | P = 5, I = 10, integrator starts at 0 | P = 0.1, I = 1.0 (≈ 2.5 Hz), integrator starts at 14 A |
| capacitor / LPF at t = 0 | 750 V / 0 V | 900 V / 900 V |
| RC enable (Step1) | 0.1 s | 0 s |
| LPF, PI, PLL rate | every 5 µs (as the SLX) | every 100 µs (as a DSP) |
| PWM switching instants | every 5 µs (as the SLX) | exact (as the ePWM) |
| new duty takes effect | one carrier period later (both) | one carrier period later (both) |
| RC (kr = −0.7, l = 2, q, Kr(z), N = 200) | as SLX | unchanged |
| Vdc reference | step profile (first 3 s at 900 V = SLX) | step profile |
| result | Vdc about 830–970 V, Im jumps 0 ↔ 30 A, grid THD 50 % and more | Vdc tracks, Im = 14.1 A, grid THD 2.9–3.2 %, PF 0.999 |

**The one-period delay comes from your own Simulink results.**

- With the delay, the C start-up matches Fig. 6.6–6.8: Vdc dips to about 480 V and overshoots to about 1105 V, Im drops to 0 at 0.05 s, and the grid current peaks at about 300 A.
- Without the delay, Vdc only reaches about 975 V.

So the PWM Generator evidently applies its new reference one carrier period later, which is exactly what l = 2 assumes.

---

## 4. Figures (all in `docs/figures/`, white background, Simulink layout)

All of them are made by `pc_sim/make_figures.py` from the same C code that runs on the board.

**Report chapter 6, SLX preset (compare with your Fig. 6.6, 6.7 and 6.8):**

- `slx_fig6_6_waveforms_0-0.375s.png`: V_grid, I grid, Vload, Iload, Vf, If. I grid peaks at about 300 A in phase b, as in Fig. 6.6.
- `slx_fig6_7_Im_and_error.png`: Im and V\*dc − Vdc (Vdc after the LPF, as in your "VdcRef − Vdc" scope).
- `slx_fig6_8_Vdc.png`
- `slx_error_currents_0-0.375s.png`, `slx_waveforms_two_cycles_at_1.9s.png`, `slx_switching_ripple_1ms.png`

![SLX Fig 6.6](docs/figures/slx_fig6_6_waveforms_0-0.375s.png)
![SLX Fig 6.7](docs/figures/slx_fig6_7_Im_and_error.png)
![SLX Fig 6.8](docs/figures/slx_fig6_8_Vdc.png)

**Same layout, tuned preset:**

- `tuned_fig6_6_waveforms_0-0.375s.png`
- `tuned_fig6_7_Im_and_error.png`
- `tuned_fig6_8_Vdc.png`
- `tuned_error_currents_0-0.375s.png`

**Vdc tracking (tuned preset, the step profile):**

- `tuned_vdc_tracking_0-20s.png`: Vdc and V\*dc, Im, V\*dc − Vdc, THD.
- `tuned_vdc_tracking_steps.png`: each step zoomed, with overshoot and settling time.
- `ki03_vdc_tracking_*.png`: the same with `Ki_vdc = 0.3`.

![tracking](docs/figures/tuned_vdc_tracking_0-20s.png)
![steps](docs/figures/tuned_vdc_tracking_steps.png)

| step | Kp 0.1, Ki 1.0 (default): overshoot / settling (2 %) | Ki 0.3: overshoot / settling |
|---|---|---|
| 900 → 1000 V | 53 % / 0.69 s | 20 % / 0.79 s |
| 1000 → 800 V | 28 % / 0.44 s | 12 % / 0.53 s |
| 800 → 700 V | 70 % / 0.49 s | 30 % / 0.73 s |
| 700 → 1100 V | 13 % / 0.61 s (Im limited at 30 A) | 5 % / 0.56 s |
| 1100 → 900 V | 28 % / 0.50 s | 11 % / 0.60 s |

Every step ends within 0.2 V of its reference with THD back at about 3 %. The large overshoot with Ki = 1.0 comes from the PI zero (Ki/Kp = 10 rad/s) sitting close to the about 15 rad/s crossover, plus the few cycles the RC needs to follow a change of Im. Ki = 0.3 moves the zero to 3 rad/s.

**Switching ripple (tuned preset):**

- `tuned_waveforms_two_cycles_at_900V.png`: two cycles at 5 µs resolution, Fig. 6.6 layout.
- `tuned_currents_at_each_Vdc_level.png`: I grid and If at 900/1000/800/700/1100 V. The ripple grows with Vdc.
- `tuned_switching_ripple_1ms.png`: 10 PWM periods, the ripple and the inverter line voltage pulses.

![ripple](docs/figures/tuned_switching_ripple_1ms.png)

---

## 5. How the SLX maps to the C code

| SLX block | value in SLX | C (`sapf_rc.c`) |
|---|---|---|
| AC Voltage Source ×3 | 311 V, 50 Hz, 0/−120/+120° | `plant_outputs()` |
| Line Parameters | 10 mΩ, 10 µH | `plant_*()` (also sets the commutation overlap) |
| Filter (L) + Universal Bridge (IGBT, Ron) | 2 mH, 1 mΩ, switched every 5 µs | `plant_advance()`, `pwm_gates_core()` |
| DC LINK Capacitor | 3400 µF, 750 V | `plant_advance()` |
| Rectified load | diode bridge + 40 Ω | `plant_outputs()` (with commutation overlap) |
| LPF (Analog Filter Design) | Butterworth N = 1, 100π rad/s | `sapf_block_lpf()` |
| Voltage Regulator / PI Controller | P 5, I 10, 0..30 A, clamping, Forward Euler | `sapf_block_pi()` |
| Constant1 | V\*dc = 900 V | `Vdc_ref`, or the step profile `vref_*` |
| Sinusoidal Measurement (PLL, 3-ph) | Kp_LF 0.2, Ki_LF 0.8, F0 50, Ts 5e-6 | `sapf_block_pll()` |
| Unity Vector [U], Product1..3, Sum4..6 | i\* = Im·U, e = i\* − i_abc | `sapf_block_pll()`, `sapf_step()` |
| Step1 | 0 → 1 at 0.1 s | `rc_enable_time` |
| Sum1, FIR1, Delay1, Delay2 | [0.25 0.5 0.25], z^−197, z^−2 | `sapf_block_rc()` (one ring buffer, N = 200) |
| Discrete Transfer Fcn, Gain1 | (20.1050004 z − 20.0950004)/z, −0.7 | `kr_b0`, `kr_b1`, `krc` |
| Delay (199), FIR2, Gain 2, Sum2 | commented out in the SLX | `rc_modified = 1` |
| Sum (+ Vpcc), PWM Generator | SVM, symmetric, 10 kHz, Ts 5e-6 | `sapf_block_pwm_sample()`, `sapf_block_pwm_gates()` |

### Assumptions (where the SLX file does not contain the details)

1. **PLL.** Its internals are in the Simscape library. I used a synchronous-frame PLL locked to sine (vₐ = V sin ωt), with the loop filter in per unit of 2π·F0. If the block works in hertz, set `sapf_p.pll_gain_scale = 6.2832`.
2. **PWM Generator.** The reference is normalised by Vdc/2, with min-max zero sequence (= SVM). It is sampled once per period in the middle of the zero vector, and applied one period later (calibrated on Fig. 6.6–6.8, see section 3).
3. **Commutation.** It is computed from the Thevenin voltages seen by the rectifier: the grid in parallel with the filter, L = Ls·Lf/(Ls+Lf). The diode snubbers (1e5 Ω, 50 nF) are not modelled.

---

## 6. Validation (on a PC, `pc_sim/run_validation.sh`)

`sapf_rc.c` is compiled **unchanged** with gcc, in single precision like the C28x FPU.

**Block tests** (`make test`, output in `docs/validation/block_tests.txt`): each block is checked against a separate double-precision implementation of the SLX block.

| block | check | max error |
|---|---|---|
| RC Control, conventional | vs krc·Kr(z)·z^−197·q(z)/(1 − z^−199 q(z)) | 3·10⁻⁷ (relative) |
| RC Control, modified | vs q(2 − q z^−N)/(1 − q z^−N)² form | 6·10⁻⁷ (relative) |
| LPF + PI, 100 µs | vs exact LPF and Simulink PID (Forward Euler, clamping, both limits) | 1 mV / 5 mA |
| LPF + PI, 5 µs | same | 0.02 V / 0.09 A (float32 rounding, see 2.2) |
| PLL | lock, 0.7 rad initial error, frequency step to 49.5 Hz | 3·10⁻⁴ |
| PWM | line-line volts = reference; min-max zero sequence; exact on-time = duty; 5 µs gates within one 10 % step and centred | 0.1 mV / 10⁻⁷ |

**Whole system vs an independent switched simulation.** `reference_switched.py` was written from the block diagram, not from the C code. It works like SimPowerSystems:

- nodal backward-Euler at a 1 µs step;
- every diode is a switch, so the commutation is simulated, not modelled;
- triangular carrier;
- controller at the same rates as the C code.

| quantity | tuned preset: C code | reference | modified RC: C | reference |
|---|---|---|---|---|
| grid current THD | 3.01 % | 2.99 % | 1.08 % | 1.08 % |
| power factor | 0.9987 | 0.9987 | 0.9993 | 0.9993 |
| Vdc at 4.0–4.5 s (after the 1000 V step) | 1000.0 V | 1000.0 V | 1000.0 V | 1000.0 V |
| largest Vdc difference over the whole 4.5 s | 0.85 V | | 0.98 V | |
| rms difference of ig_a / il_a / if_a (last cycle) | 0.09 / 0.08 / 0.08 A | | 0.09 / 0.09 / 0.09 A | |

The switching ripple matches point by point: `docs/validation/tuned_ripple.png`.

The SLX preset matches exactly through the deterministic start-up (0–0.25 s). After that both fall into the same Im on/off limit cycle, which drifts in phase. The mean values agree: Vdc 900 V, peak-to-peak 136 / 129 V, grid power 6.2 / 6.3 kW.

![ripple validation](docs/validation/tuned_ripple.png)

---

## 7. Re-run on a PC

```bash
cd pll_rc_sapf/pc_sim
```

```bash
make test
```

```bash
python3 make_figures.py
```

```bash
./run_validation.sh
```

Single runs:

```bash
./sapf_sim 1 20 /tmp/run fine=2.9:2.94
```

```bash
./sapf_sim 0 2 /tmp/run Ki_vdc=0.3 pwm_exact=1
```

Requirements: gcc, Python 3 with numpy and matplotlib.
