# PLL + repetitive control SAPF on the F28379D (C version of `PLL_RC.slx`)

This folder is a second CCS project. It contains the controller of `PLL_RC.slx` written in C:

- the PLL
- the DC-link PI
- the unit-vector reference
- the repetitive controller (RC)
- the SVM modulator

It also contains a model of the power circuit, so that the **whole SAPF runs on the LaunchPad**. This is processor-in-the-loop, like the GCI project: every 100 µs the board measures the simulated grid, runs the controller, and advances the simulated circuit. CCS only reads the results.

```
pll_rc_sapf/
  sapf_rc.h, sapf_rc.c     controller + power-circuit model (plain C, float only)
  main.c                   board: 10 kHz ePWM interrupt, CCS graph buffers, commands
  PLL_RC_SAPF.projectspec  CCS import file
  2837xD_RAM_lnk_cpu1_sapf.cmd   linker file (program in RAM)
  pc_sim/                  the same C code built on a PC + the validation
  docs/validation/         plots and tables from the validation
  model/                   PLL_RC.slx (the model converted here) and your
                           PLL_RC_standalone_v2.m, for reference
```

The TI device-support files are shared with the first project (`../src`).

---

## 1. Run it on the board

1. **Set the C2000Ware path.** Open `PLL_RC_SAPF.projectspec` in a text editor. Set the `C2000WARE_ROOT` line to the same folder you used for the first project.
2. **Import.** In CCS use **File > Import Projects** and choose `PLL_RC_SAPF.projectspec`. The project is called **`PLL_RC_SAPF_F28379D`**.
3. **Build.** Right-click the project and choose **Build Project**. It should finish with 0 errors.
4. **Debug.** In the Debug panel dropdown, select `PLL_RC_SAPF_F28379D` and press the green debug arrow. Choose **C28xx_CPU1** if CCS asks for a core. It stops at `main()`.
5. **Run.** Press **Resume** (F8).

Use the same board connection as before. Stop the other project's debug session first.

### Watch these (Expressions / WATCH, with continuous refresh)

| expression | meaning | tuned preset, steady state |
|---|---|---|
| `sapf.t` | simulated time [s] | keeps increasing in real time |
| `sapf.Vdc` | DC-link voltage [V] | 900.0 |
| `sapf.Im` | voltage-regulator output [A] | 14.2 |
| `sapf.thd_ig[0]` | THD of the grid current, phase a [%] (h ≤ 50) | ≈ 3.2 |
| `sapf.thd_il` | THD of the load current [%] | ≈ 29.9 |
| `sapf.pf_grid` | power factor at the grid | 0.998 |
| `sapf.ig_rms[0]`, `sapf.il_rms` | rms grid / load current [A] | 10.1 / 10.5 |
| `sapf.pll_f` | PLL frequency [Hz] | 50.00 |
| `sapf.n_duty_sat` | samples with over-modulation | 0 |
| `isr_us`, `isr_us_max` | interrupt execution time [µs] out of 100 µs | (measure it) |

### Graphs (View > Graph > Time, 32-bit floating point)

| start address | capacity | sampling rate | shows |
|---|---|---|---|
| `log_ig_a`, `log_il_a`, `log_istar_a` | 400 | 10000 Hz | grid current, load current and reference over the last two 50 Hz cycles |
| `log_if_a` | 400 | 10000 Hz | filter (inverter) current |
| `log_vpcc_a` | 400 | 10000 Hz | PCC voltage |
| `trend_vdc`, `trend_im`, `trend_thd` | 600 | 200 Hz | first 3 s after a start, restart or load step |

![what the graphs should show](docs/validation/board_preview_tuned.png)

### Commands (type a new value in the Expressions window)

| write | effect |
|---|---|
| `preset = 0` then `restart = 1` | restart with the **exact values of your SLX** |
| `preset = 1` then `restart = 1` | restart with the **tuned preset** (default) |
| `restart = 2` | restart from t = 0 and keep your edits in `sapf_p` |
| `step_Rload = 20` | load step to 20 Ω now (40 Ω → 20 Ω doubles the load), and record a new 3 s trend |
| `sapf_p.krc = -0.5` | change the RC gain while it runs (any `sapf_p.` field works the same way) |
| `sapf_p.rc_modified = 1` then `restart = 2` | switch to the modified RC with squared sensitivity |
| `pause = 1` / `pause = 0` | freeze / continue the simulation |

The duty cycles also drive ePWM1-3 (GPIO0-5, A = upper switch, B = complement, no dead band). DAC A and DAC B output `ig_a` and `il_a` (±30 A over the DAC range) for an oscilloscope. The real PWM pins load the new duty one period later than the simulated inverter, because of the shadow registers. This only affects those pins.

---

## 2. Two presets

`sapf_params_preset()` in `sapf_rc.c` holds both presets. Every value is commented with the SLX block it comes from.

| | **SLX** (`preset = 0`) | **tuned** (`preset = 1`, default) |
|---|---|---|
| Vdc PI | P = 5, I = 10, integrator starts at 0 | P = 0.1, I = 1.0 (about 2.5 Hz crossover), integrator starts at 14 A |
| capacitor / LPF at t = 0 | 750 V / 0 V | 900 V / 900 V |
| RC enable (Step1) | 0.1 s | 0 s |
| computation delay | 0 (Simulink timing) | 1 sample (real DSP timing) |
| RC (kr = −0.7, l = 2, q, Kr(z), N = 200) | as SLX | **unchanged** |
| result | Vdc oscillates 850–950 V, Im jumps 0 ↔ 30 A, grid THD 27–34 % | Vdc = 900 V, Im = 14.2 A, grid THD 3.2 %, PF 0.998 |

**The SLX preset reproduces what your report describes.** Im switches between 0 and 30 A, and Vdc oscillates around 900 V. There is also a large start-up transient: Vdc falls to about 460 V and the grid current reaches about 290 A in one phase (your report says about 300 A). That transient comes from the LPF starting at 0 V while the PWM generator divides by the filtered Vdc.

**The tuned preset applies items 1 and 2 of section 6.7 of your report** ("planned tuning"):

- slower PI with its integrator started at the expected Im;
- capacitor, filter and reference starting at the same voltage;
- RC enabled at t = 0, since the PLL is locked from the start.

It also adds the one-sample computation delay that your choice l = 2 assumes (report, section 6.2.5). With the Simulink timing (no delay), l = 2 is one sample too many. That case is still stable but worse: 3.9 % THD instead of 3.2 %. Without the delay, the modified RC and l = 3 are unstable.

With `rc_modified = 1` (your objective 5) the tuned preset reaches **1.2 % grid THD**.

---

## 3. How the SLX maps to the C code

| SLX block | value in SLX | C (`sapf_rc.c`) |
|---|---|---|
| AC Voltage Source ×3 | 311 V, 50 Hz, 0/−120/+120° | `grid_voltages()` |
| Line Parameters | 10 mΩ, 10 µH | `plant_*()` |
| Filter (L) + Universal Bridge Ron | 2 mH, 1 mΩ | `plant_*()` |
| DC LINK Capacitor | 3400 µF, 750 V initial | `plant_advance()` |
| Rectified load | diode bridge + 40 Ω | `plant_measure()` |
| LPF (Analog Filter Design) | Butterworth N = 1, 100π rad/s | `sapf_block_lpf()` |
| Voltage Regulator / PI Controller | P 5, I 10, limits 0..30, clamping, Forward Euler | `sapf_block_pi()` |
| Constant1 | V*dc = 900 V | `Vdc_ref` |
| Sinusoidal Measurement (PLL, 3-ph) | Kp_LF 0.2, Ki_LF 0.8, F0 50 | `sapf_block_pll()` |
| Unity Vector [U] | sin θ, sin(θ − 2π/3), sin(θ + 2π/3) | `sapf_block_pll()` |
| Product1..3, Sum4..6 | i* = Im·U, e = i* − i_abc | `controller_step()` |
| Step1 | 0 → 1 at 0.1 s | `rc_enable_time` |
| Rate Transition / Rate Transition1 | 5 µs ↔ 100 µs | the ISR runs at 100 µs |
| Sum1, Discrete FIR Filter1 | [0.25 0.5 0.25] | `sapf_block_rc()` |
| Delay1, Delay2 | z^−197, z^−2 | one ring buffer of N = 200 |
| Discrete Transfer Fcn | (20.1050004 z − 20.0950004)/z | `kr_b0`, `kr_b1` |
| Gain1 | −0.7 | `krc` |
| Delay (199), FIR2, Gain 2, Sum2 | commented out in the SLX | `rc_modified = 1` |
| Sum (+ Vpcc), PWM Generator (2-level, SVM) | symmetric, 10 kHz | `sapf_block_pwm()` |

### Assumptions where the SLX does not contain the details

1. **PLL block internals.** These live in the Simscape library, not in the SLX. I used a standard synchronous-frame PLL locked to sine (vₐ = V sin ωt), with its loop filter in per unit of 2π·F0. With that assumption, Kp_LF = 0.2 / Ki_LF = 0.8 give a well-damped loop. If the block works in hertz instead, set `sapf_p.pll_gain_scale = 6.2832`. In steady state it makes no difference, because the simulated grid is ideal.
2. **PWM Generator.** The reference is normalised by Vdc/2, with min-max zero sequence (= SVM). It is sampled at the carrier valley, which is the same instant as the RC sample.
3. **Rates.** In the SLX the PI and the PLL run at 5 µs. Here everything runs at 100 µs, and the analogue LPF is discretised with backward Euler. The block tests below show the effect is negligible.
4. **Power circuit.** The inverter is averaged over each PWM period. This is exact at the sampling instants of symmetric PWM, but the 10 kHz ripple is not simulated. The rectifier commutates instantly, ignoring the ~55 µs overlap that the 10 µH line causes. Because of that, the grid-current spikes at commutation are larger, and the THD is about 0.2 % higher than in the switched reference.
5. **SLX PWM resolution.** In your SLX the PWM generator samples at 5 µs. Its pulse widths are therefore multiples of 10 µs (10 % duty steps), which adds switching-noise distortion that this C version does not have.

---

## 4. Validation (done on a PC, before the board)

Everything in `pc_sim/` compiles `sapf_rc.c` **unchanged** with gcc, in single precision like the C28x FPU. `./run_validation.sh` regenerates every file in `docs/validation/`.

### 4.1 Block tests: `make test`

Each controller block is driven with test signals and compared with a separate double-precision implementation of the SLX block (`test_blocks.py`). Full output: [docs/validation/block_tests.txt](docs/validation/block_tests.txt).

| block | check | max error |
|---|---|---|
| RC Control (conventional) | output vs transfer function krc·Kr(z)·z^−197·q(z)/(1 − z^−199 q(z)), 3 phases | 3·10⁻⁷ (relative) |
| RC Control (modified) | vs q(2 − q z^−N)/(1 − q z^−N)² form | 6·10⁻⁷ (relative) |
| LPF | vs backward Euler of 100π/(s + 100π) | 1 mV |
| Voltage Regulator PI | vs Simulink PID (Forward Euler, limits, clamping), incl. both saturations | 9 µA |
| PLL | lock at 50 Hz, frequency step to 49.5 Hz, 0.7 rad initial error | 3·10⁻⁴ |
| PWM (SVM) | line-line voltage = reference; max(d) + min(d) = 1; limits | 0.1 mV |

### 4.2 Whole system vs an independent switched simulation

`pc_sim/reference_switched.py` was written from the block diagram, **not** from the C code. It works like SimPowerSystems:

- switched IGBT bridge with a real triangular carrier;
- diodes as Ron/Roff switches;
- the 10 µH line as a state, so commutation overlap is simulated;
- backward-Euler companion models at a 1 µs step;
- controller blocks at the SLX rates.

`compare.py` puts the two side by side.

**Tuned preset:** the curves lie on top of each other.

| quantity (last 0.5 s of 3 s) | C code (board) | switched reference |
|---|---|---|
| grid current THD (h ≤ 50) | 3.18 % | 2.99 % |
| load current THD | 29.85 % | 29.87 % |
| Vdc | 900.0 V | 900.0 V |
| Im | 14.20 A | 14.21 A |
| power factor | 0.998 | 0.999 |
| rms difference of i_grid,a | 0.32 A (signal 10.1 A rms) | |

![tuned overview](docs/validation/tuned_overview.png)
![tuned steady state](docs/validation/tuned_steady.png)

**SLX preset:** the same limit cycle appears in both: Vdc 850–950 V, Im 0 ↔ 30 A, same period. Because it is a limit cycle, the two drift slightly apart in phase. Mean values: Vdc 900.0 / 899.6 V, peak-to-peak 98.9 / 98.8 V, PF 0.78 / 0.77.

![SLX overview](docs/validation/slx_overview.png)

**Modified RC:** THD 1.16 % (C) vs 1.08 % (reference). Plots: `docs/validation/tuned_modified_rc_*`.

Other checks:

- A 60 s run shows no drift: Vdc stays at 900.0 V and THD at 3.2 % from 1 s to 60 s.
- Load steps 40 → 20 Ω and 40 → 80 Ω: THD is back below 4 % within 0.1–0.3 s. Vdc is back within ±5 V of 900 V after 0.4–0.6 s. For the 40 → 20 Ω step, Vdc dips to 769 V on the way.

---

## 5. Re-run the validation on a PC

```bash
cd pll_rc_sapf/pc_sim
```

```bash
make test
```

```bash
./run_validation.sh
```

Single runs:

```bash
./sapf_sim 1 3.0 out.csv
```

```bash
./sapf_sim 0 1.5 out.csv krc=-0.5 rc_l=1
```

```bash
python3 reference_switched.py 1 1.5 ref.csv h=1e-6
```

Requirements: gcc, Python 3 with numpy and matplotlib.
