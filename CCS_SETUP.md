# Running this project on the LAUNCHXL-F28379D with CCS

All the computation (grid model, PLL, P/Q and current controllers, inverter
plant model) runs **on the board** in a 10 kHz ePWM interrupt. CCS only
reads the board's memory over the USB debug link (XDS100v2) and shows it.
Nothing is computed on your PC.

## 1. Point the project at your C2000Ware

`GCI_PIL_F28379D.projectspec` points at your C2000Ware 6.00 install (the folder
that contains `device_support`):

```xml
<pathVariable name="C2000WARE_ROOT" path="C:\ti\c2000\C2000Ware_6_00_00_00" scope="project" />
```

Change it only if C2000Ware is installed somewhere else.

## 2. Import into CCS

* **CCS 20 or later:** `File > Import Projects...` and select the `.projectspec` file.
* **CCS 12 or older:** `Project > Import CCS Projects...`, browse to the repo
  folder and tick `GCI_PIL_F28379D`.

The source files are **linked**, not copied, so editing `main.c` in CCS edits
`src/main.c` in this repository.

## 3. Build

Right-click the project, then `Build Project` (hammer icon). The result
should be `GCI_PIL_F28379D.out` and no errors.

The project already has these settings:

| Setting | Value | Why |
|---|---|---|
| Device | TMS320F28379D | |
| Predefined symbols | `CPU1`, `_LAUNCHXL_F28379D` | `_LAUNCHXL_F28379D` sets the 200 MHz clock for the LaunchPad's 10 MHz crystal. Without it the ISR runs at 5 kHz instead of 10 kHz. |
| `--float_support=fpu32 --tmu_support=tmu0` | | Gives the hardware FPU and the `__sin` / `__cos` TMU instructions |
| Output format | COFF | In COFF, `double` is 32 bits. The code uses double constants (`2.0/3.0`, `M_PI`), and under EABI these become slow software 64-bit math inside the ISR. |
| Linker files | `2837xD_RAM_lnk_cpu1.cmd` + `F2837xD_Headers_nonBIOS_cpu1.cmd` | The program runs from RAM, and the debugger loads it on every run. |

## 4. Connect the board and run

1. Plug in the LaunchPad over USB. Windows should show the XDS100v2 drivers.
2. Open `targetConfigs/testTargetConfiguration.ccxml` in the project, click
   **Test Connection**, and check that it ends in *succeeded*.
3. Click **Debug** (bug icon). CCS connects and flashes the program into RAM.
   It may ask which core: choose **C28xx_CPU1** only. CPU2 is not used.
4. Execution stops at `main()`. Press **Resume** (F8). The control loop is
   now running on the board.

## 5. See the output in CCS

### Live numbers: Expressions window
`View > Expressions` and add for example:

```
isr_count   pdq   qdq   pref   qref   id   iq   f   vd   vq
```

Click the **Continuous Refresh** button (the circular yellow arrows) in the
Expressions window. The values update while the board runs. If
`isr_count` keeps increasing, the board is executing the ISR.

**Change setpoints live:** click the value of `pref` (e.g. 3000) or `qref`,
type a new number such as `qref = 3000`, and press Enter. The board's
controller follows the new setpoint and `pdq` / `qdq` move to it.

### Waveforms: Graph tool
The ISR fills circular buffers that CCS can plot:

| Buffer | Signal | Sampling rate | Window |
|---|---|---|---|
| `log_va` | grid voltage phase a | 10000 Hz | 40 ms (2 cycles) |
| `log_ia` | inverter current phase a | 10000 Hz | 40 ms |
| `log_p` | active power `pdq` | 500 Hz | 0.8 s |
| `log_q` | reactive power `qdq` | 500 Hz | 0.8 s |

`Tools > Graph > Dual Time` (or Single Time), then set:

* Acquisition Buffer Size: `400`
* DSP Data Type: `32 bit floating point`
* Sampling Rate Hz: `10000` (for va/ia) or `500` (for P/Q)
* Start Address A: `log_va`, Start Address B: `log_ia`
* Display Data Size: `400`

Turn on **Continuous Refresh** in the graph toolbar. The buffers are
circular, so the newest sample is at index `log_idx` / `log_pq_idx`.

### Scope (optional)
The code also writes `va` and `ia` to DAC-A and DAC-B. You can see them on an
oscilloscope from the LaunchPad DAC pins. PWM signals come out on GPIO0 to
GPIO5 (EPWM1A/B to EPWM3A/B).

## 6. Troubleshooting

| Problem | Fix |
|---|---|
| `cannot open source file "F28x_Project.h"` | `C2000WARE_ROOT` is wrong. Fix it in Project Properties > Build > Variables (or Linked Resources), or edit the projectspec and import again. |
| `__sin` undefined / unresolved | Check that `--tmu_support=tmu0` and `--float_support=fpu32` are set (Properties > Build > C2000 Compiler > Processor Options). |
| Linker "placement fails" / memory overflow | Your code grew too much for the RAM blocks. Move sections in `2837xD_RAM_lnk_cpu1.cmd` to larger GS RAM blocks. |
| Test Connection fails | Re-plug USB, try another cable or port, and close any other CCS instance. On the LaunchPad, check the boot switches and that the JTAG jumpers are on. |
| Expressions show "Error: unable to read" while running | Make sure **Continuous Refresh** is used. Don't single-step while the ISR is running, and if needed Suspend first and then read. |

## 7. Putting your own power-system code in

The project is a template:

* **Once at startup:** setup and coefficient calculation go in `main()` before `while(1)`.
* **Every 100 µs (10 kHz):** your per-sample algorithm goes in `epwm1_isr()`.
  Keep the final two lines (`PIEACK` and `ETCLR`).
* **Sample time:** change `TBPRD` (2500 means 10 kHz with this clock setup)
  and `sampling_time` together.
* **Viewing your own signals:** log them into the `log_*` buffers, or make them
  global variables and add them to the Expressions window.
