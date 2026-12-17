/*
 * sapf_rc.h - PLL + repetitive-controller (RC) shunt active power filter
 *
 * C version of the Simulink model PLL_RC.slx (3-phase, 3-wire SAPF feeding a
 * diode-rectifier load, RC current control after Pandove & Singh).
 *
 * The same two files (sapf_rc.h / sapf_rc.c) are compiled
 *   - by the TI C2000 compiler for the F28379D (processor-in-the-loop: the
 *     power circuit is simulated on the board, next to the controller), and
 *   - by gcc on a PC, for the off-board validation in pc_sim/.
 * They use only float arithmetic and need no TI header.
 *
 * Sign conventions (same as the measurement blocks of the SLX):
 *   ig : grid current, grid -> PCC            ("Three-Phase V-I Measurement")
 *   il : load current, PCC -> rectifier       ("Three-Phase V-I Measurement2")
 *   iff: filter current, PCC -> inverter      ("Three-Phase V-I Measurement1")
 *   so that ig = il + iff.
 */
#ifndef SAPF_RC_H
#define SAPF_RC_H

#include <stdint.h>

#define SAPF_NMAX 256           /* max samples per fundamental period (RC memory) */
#define SAPF_THD_HMAX 50        /* highest harmonic in the THD (IEEE 519)         */

/* ------------------------------------------------------------------------- */
/* Parameters. Every field is a plain variable so it can be changed from the */
/* CCS Expressions window while the board runs.                              */
/* ------------------------------------------------------------------------- */
typedef struct {
    /* --- power circuit (SLX root level) --- */
    float Vs_pk;        /* V    AC Voltage Source amplitude (phase peak)        */
    float f_grid;       /* Hz   AC Voltage Source frequency                     */
    float Rs;           /* Ohm  Line Parameters R                               */
    float Ls;           /* H    Line Parameters L                               */
    float Lf;           /* H    Filter (coupling inductor)                      */
    float Rf;           /* Ohm  series resistance of the filter path (IGBT Ron) */
    float Cdc;          /* F    DC LINK Capacitor                               */
    float Vdc0;         /* V    initial capacitor voltage                       */
    float Rload;        /* Ohm  Rectified load: R on the DC side                */
    float Lload;        /* H    Rectified load: L on the DC side (0 = pure R)   */

    /* --- sampling --- */
    float Ts;           /* s    controller step = plant step (ISR period)       */

    /* --- Voltage Regulator subsystem --- */
    float Vdc_ref;      /* V    Constant1                                       */
    float Kp_vdc;       /* A/V  PI Controller P                                 */
    float Ki_vdc;       /* A/Vs PI Controller I                                 */
    float Im_min;       /* A    PI lower saturation limit                       */
    float Im_max;       /* A    PI upper saturation limit                       */
    float Im_init;      /* A    PI integrator initial condition                 */

    /* --- Vdc measurement low-pass filter (Inverter + DC link / LPF) --- */
    float lpf_wc;       /* rad/s  first-order Butterworth cut-off               */
    int16_t lpf_start_at_vdc0;  /* 0: filter output starts at 0 V (as the SLX)  */

    /* --- PLL: "Sinusoidal Measurement (PLL, Three-Phase)" --- */
    float pll_kp;       /* Kp_LF                                                */
    float pll_ki;       /* Ki_LF                                                */
    float pll_f0;       /* Hz  F0 (also sets N = 1/(F0*Ts))                     */
    float pll_theta0;   /* rad Theta0                                           */
    float pll_gain_scale; /* loop-filter output scaling, see sapf_rc.c          */

    /* --- RC Control subsystem --- */
    float rc_enable_time; /* s  Step1 time (error multiplied by 0 before it)    */
    float krc;          /* Gain1                                                */
    float kr_b0;        /* Discrete Transfer Fcn numerator(1)                   */
    float kr_b1;        /* Discrete Transfer Fcn numerator(2)  (denominator z)  */
    float q0, q1, q2;   /* Discrete FIR Filter1 coefficients                    */
    int16_t rc_l;       /* l: Delay2 length; Delay1 = N - l - 1                 */
    int16_t rc_modified;/* 0: conventional RC (as wired in the SLX)
                           1: modified RC, S = (1 - q z^-N)^2 (the commented
                              Delay/FIR2/Gain 2/Sum2 blocks of the SLX)         */
    int16_t use_vpcc_ff;/* 1: RC output + Vpcc -> PWM (as the SLX)              */
    int16_t ctrl_delay; /* 0: duty applied in the same period (SLX timing)
                           1: applied one period later (real DSP timing)        */
} SapfParams;

/* ------------------------------------------------------------------------- */
/* Simulation + controller state.                                            */
/* ------------------------------------------------------------------------- */
typedef struct {
    /* time */
    uint32_t k;             /* sample counter, t = k*Ts                         */
    float t;                /* s (for display only)                             */
    float ph_grid;          /* grid phase in cycles, 0..1                       */
    int16_t N;              /* samples per fundamental period (200)             */

    /* plant states */
    float lam[3];           /* (Ls+Lf)*iff + Ls*il  (flux-like, continuous)     */
    float Vdc;              /* V  true capacitor voltage                         */
    float id;               /* A  DC-side load current (only if Lload > 0)       */
    float u_prev[3];        /* V  inverter phase voltage of the last period      */

    /* plant outputs = measurements at t_k */
    float vs[3];            /* source voltage                                    */
    float vpcc[3];          /* PCC voltage (phase to ground)                     */
    float ig[3];            /* grid current                                      */
    float il[3];            /* load current                                      */
    float iff[3];           /* filter current, PCC -> inverter                   */

    /* controller: DC measurement + voltage regulator */
    float vdc_f;            /* V  filtered Vdc                                   */
    float pi_int;           /* A  PI integrator                                  */
    float Im;               /* A  current magnitude (PI output)                  */

    /* controller: PLL */
    float pll_th;           /* rad  angle (wt)                                   */
    float pll_int;          /* loop-filter integrator                            */
    float pll_f;            /* Hz   frequency                                    */
    float pll_mag;          /* V    amplitude                                    */
    float pll_err;          /* phase-detector output (sin of the phase error)    */

    /* controller: reference generator */
    float istar[3];         /* A  reference grid current Im*U                    */
    float ierr[3];          /* A  error into the RC (after the enable step)      */
    int16_t rc_on;          /* 1 after Step1                                     */

    /* controller: repetitive controller */
    float fir1_x1[3], fir1_x2[3];   /* Discrete FIR Filter1 states                */
    float fir2_x1[3], fir2_x2[3];   /* FIR2 states (modified RC only)             */
    float tf_prev[3];               /* Discrete Transfer Fcn state                */
    float vrc[3];                   /* V  RC output after Gain1                   */
    float rc_s[SAPF_NMAX][3];       /* memory: Delay1 + Delay2 (FIR1/Sum2 output) */
    float rc_q1[SAPF_NMAX][3];      /* memory: Delay 199 (modified RC only)       */
    int16_t rc_w;                   /* ring-buffer write index                    */

    /* modulator */
    float vref[3];          /* V  voltage reference into the PWM generator       */
    float duty[3];          /* upper-switch duty computed at t_k (0..1)          */
    float duty_hold[3];     /* duty of the previous step (ctrl_delay = 1)        */
    float duty_applied[3];  /* duty applied over [t_k, t_k+1)                    */

    /* metering: the ISR copies every fundamental cycle (N samples) into a
       buffer; sapf_meter_update(), called from the background loop, does
       the DFT. THD = harmonics 2..SAPF_THD_HMAX over the fundamental.      */
    int16_t cyc_n;                  /* sample index inside the cycle         */
    int16_t cyc_fill;               /* buffer being filled by the ISR (0/1)  */
    volatile int16_t cyc_ready;     /* buffer waiting for analysis, -1: none */
    float cyc_buf[2][5][SAPF_NMAX]; /* ig a,b,c / il a / vpcc a              */
    float sin_tab[SAPF_NMAX];       /* sin(2*pi*n/N)                         */
    float cos_tab[SAPF_NMAX];       /* cos(2*pi*n/N)                         */
    float thd_ig[3];        /* %  THD of the grid currents (last analysed cycle) */
    float thd_il;           /* %  THD of the load current, phase a               */
    float ig_rms[3];        /* A  rms grid currents                              */
    float il_rms;           /* A  rms load current, phase a                      */
    float ig1_pk;           /* A  fundamental peak of ig_a                       */
    float pf_grid;          /*    power factor at the grid, phase a              */
    uint32_t cycles;        /* analysed cycles                                   */

    /* health */
    uint32_t n_duty_sat;    /* samples with a saturated duty (over-modulation)   */
} SapfState;

/* presets */
#define SAPF_PRESET_SLX    0    /* exactly the values of PLL_RC.slx              */
#define SAPF_PRESET_TUNED  1    /* SLX + the "planned tuning" of the report      */

void sapf_params_preset(SapfParams *p, int16_t preset);
void sapf_init(SapfState *s, const SapfParams *p);
void sapf_step(SapfState *s, const SapfParams *p);  /* advance one Ts (ISR)          */
void sapf_meter_update(SapfState *s);               /* THD etc. (background loop)    */

/* the controller blocks, called in this order by sapf_step(); exported for
   the block tests in pc_sim/ */
void sapf_block_lpf(SapfState *s, const SapfParams *p);
void sapf_block_pi(SapfState *s, const SapfParams *p);
void sapf_block_pll(SapfState *s, const SapfParams *p, float U[3]);
void sapf_block_rc(SapfState *s, const SapfParams *p);
void sapf_block_pwm(SapfState *s, const SapfParams *p);

#endif /* SAPF_RC_H */
