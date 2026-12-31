/*
 * sapf_rc.h - PLL + repetitive-controller (RC) shunt active power filter
 *
 * C version of the Simulink model PLL_RC.slx (3-phase, 3-wire SAPF feeding a
 * diode-rectifier load, RC current control after Pandove & Singh).
 *
 *   every h  = 5 us  : power circuit (switched inverter, rectifier with
 *                      commutation overlap, DC link) and the PWM comparator;
 *                      with ctrl_at_h = 1 also the Vdc low-pass filter, the
 *                      PI voltage regulator and the PLL (as in the SLX)
 *   every Ts = 100 us: sampling at the middle of the zero vector, the
 *                      repetitive controller, the PWM reference; with
 *                      ctrl_at_h = 0 also LPF, PI and PLL (as on a DSP)
 *                      (= one call of sapf_step(), the 10 kHz interrupt)
 *
 * Portable code (single-precision float only): compiled by the TI C2000
 * compiler for the F28379D (processor-in-the-loop, board layer in main.c).
 * On the C28x, SAPF_SINPU/SAPF_COSPU/SAPF_SQRT map to TMU/FPU intrinsics.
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

#define SAPF_NMAX        256    /* max RC samples per fundamental period         */
#define SAPF_SUBMAX      400    /* max base steps per RC step (Ts/h)             */
#define SAPF_THD_HMAX    50     /* highest harmonic in the THD (IEEE 519)        */
#define SAPF_PROFILE_MAX 8      /* steps in the Vdc reference profile            */
#define SAPF_SCOPE_N     1000   /* points per scope channel                      */
#define SAPF_SCOPE_CH    12     /* vpcc a,b,c  ig a,b,c  il a,b,c  iff a,b,c      */
#define SAPF_TREND_N     2000   /* points per trend channel (20 s at 100 Hz)     */
#define SAPF_TREND_DEC   100    /* one trend point every 100 RC steps = 10 ms    */
#define SAPF_TREND_FIFO  32

/* ------------------------------------------------------------------------- */
/* Parameters. Every field can be changed from the CCS Expressions window.   */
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

    /* --- rates --- */
    float Ts;           /* s  RC rate = carrier period = interrupt period (1e-4) */
    float h;            /* s  base step: circuit, PWM, LPF, PI, PLL (5e-6)       */
    int16_t pwm_exact;  /* 0: gates change only every h, like the SLX PWM
                              Generator with Ts = 5e-6 (10 us pulse steps)
                           1: exact switching instants inside each h, like
                              the ePWM of the F28379D (10 ns resolution)        */
    int16_t ctrl_at_h;  /* 1: LPF, PI and PLL run every h = 5 us (they inherit
                              the solver step in the SLX)
                           0: they run once per Ts = 100 us at the sampling
                              instant, like the rest of a DSP controller        */

    /* --- Voltage Regulator subsystem --- */
    float Vdc_ref;      /* V    Constant1 (used when vref_profile = 0)          */
    float Kp_vdc;       /* A/V  PI Controller P                                 */
    float Ki_vdc;       /* A/Vs PI Controller I                                 */
    float Im_min;       /* A    PI lower saturation limit                       */
    float Im_max;       /* A    PI upper saturation limit                       */
    float Im_init;      /* A    PI integrator initial condition                 */
    int16_t vref_profile;            /* 1: Vdc reference follows the steps below */
    int16_t vref_steps;              /* number of steps used                     */
    float vref_dur[SAPF_PROFILE_MAX];/* s  duration of each step (last one holds) */
    float vref_val[SAPF_PROFILE_MAX];/* V  reference during each step             */

    /* --- Vdc measurement low-pass filter (Inverter + DC link / LPF) --- */
    float lpf_wc;       /* rad/s  first-order Butterworth cut-off               */
    int16_t lpf_start_at_vdc0;  /* 0: filter output starts at 0 V (as the SLX)  */

    /* --- PLL: "Sinusoidal Measurement (PLL, Three-Phase)", Ts = h --- */
    float pll_kp;       /* Kp_LF                                                */
    float pll_ki;       /* Ki_LF                                                */
    float pll_f0;       /* Hz  F0 (also sets N = 1/(F0*Ts))                     */
    float pll_theta0;   /* rad Theta0                                           */
    float pll_gain_scale; /* loop-filter output scaling, see sapf_rc.c          */

    /* --- RC Control subsystem (runs every Ts) --- */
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
    int16_t ctrl_delay; /* 0: new reference used in the same carrier period
                              (Simulink timing)
                           1: used one period later (real DSP timing)           */
} SapfParams;

/* ------------------------------------------------------------------------- */
/* Simulation + controller state                                             */
/* ------------------------------------------------------------------------- */
typedef struct {
    /* time */
    uint32_t k;             /* RC steps (interrupts) since the start             */
    uint32_t nb;            /* base steps since the start                        */
    float t;                /* s  time at the start of the next interrupt        */
    float ph_grid;          /* grid phase in cycles, 0..1                        */
    float ph_r;             /* phase at the start of the present cycle           */
    float ph_dph;           /* phase step used since then (f_grid * h)           */
    uint32_t ph_m;          /* base steps since the start of the cycle: the phase
                               is ph_r + ph_m*dph, not a running float sum (that
                               rounds the same way every step and made the grid
                               run at 49.99875 Hz)                               */
    int16_t N;              /* RC samples per fundamental period (200)           */
    int16_t nsub;           /* base steps per RC step (20)                       */
    int16_t wrapped;        /* 1 in the base step where the grid phase wraps     */

    /* power circuit states */
    float lam[3];           /* (Ls+Lf)*iff + Ls*il  (flux-like, continuous)      */
    float Vdc;              /* V  capacitor voltage                              */
    float id;               /* A  DC-side load current (only if Lload > 0)       */
    float u[3];             /* V  inverter phase voltage of the last base step   */
    int16_t bp, bm;         /* rectifier: phase on the + rail / on the - rail    */
    int16_t com;            /* commutation: 0 none, +1 on the + rail, -1 on -    */
    int16_t qc;             /* incoming phase during the commutation             */
    float cc;               /* A  current already taken over by qc               */
    float idc;              /* A  rectifier DC current                           */

    /* circuit outputs at the present base step */
    float vs[3];            /* source voltage                                    */
    float vhat[3];          /* PCC voltage without the rectifier di/dt term      */
    float vpcc[3];          /* PCC voltage (phase to ground)                     */
    float ig[3];            /* grid current                                      */
    float il[3];            /* load current                                      */
    float iff[3];           /* filter current, PCC -> inverter                   */

    /* the same quantities sampled at t_k (RC sample, carrier peak) */
    float smp_vpcc[3], smp_ig[3], smp_il[3], smp_iff[3], smp_Vdc;

    /* modulator */
    float m[3];             /* modulation (after SVM) in use, -1..1              */
    float m_hold[3];        /* modulation waiting one period (ctrl_delay = 1)    */
    float duty[3];          /* duty of the modulation in use, 0..1               */
    float vref[3];          /* V  voltage reference into the PWM generator       */
    int16_t gate[3];        /* upper-switch gate in the present base step        */
    float gfrac[3];         /* on-fraction of the upper switch in that step      */

    /* controller: DC measurement + voltage regulator */
    float vdc_ref_now;      /* V  reference in use (profile or Vdc_ref)          */
    float vdc_f;            /* V  filtered Vdc                                   */
    float pi_int;           /* A  PI integrator                                  */
    float Im;               /* A  current magnitude (PI output)                  */

    /* controller: PLL */
    float pll_ph;           /* cycles, angle wt/(2 pi)                           */
    float pll_th;           /* rad   angle wt (display)                          */
    float pll_int;          /* loop-filter integrator                            */
    float pll_f;            /* Hz    frequency                                   */
    float pll_mag;          /* V     amplitude                                   */
    float pll_err;          /* phase-detector output (sin of the phase error)    */
    float U[3];             /* unit vector                                       */

    /* controller: reference generator */
    float istar[3];         /* A  reference grid current Im*U (at t_k)           */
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

    /* metering: the interrupt copies every fundamental cycle (N samples at
       t_k) into a buffer; sapf_meter_update(), called from the background
       loop, does the DFT. THD = harmonics 2..SAPF_THD_HMAX / fundamental.  */
    int16_t cyc_n;
    int16_t cyc_fill;
    volatile int16_t cyc_ready;
    float cyc_buf[2][5][SAPF_NMAX]; /* ig a,b,c / il a / vpcc a              */
    float sin_tab[SAPF_NMAX];
    float cos_tab[SAPF_NMAX];
    float thd_ig[3];        /* %  THD of the grid currents (last analysed cycle) */
    float thd_il;           /* %  THD of the load current, phase a               */
    float ig_rms[3];        /* A  rms grid currents                              */
    float il_rms;           /* A  rms load current, phase a                      */
    float ig1_pk;           /* A  fundamental peak of ig_a                       */
    float pf_grid;          /*    power factor at the grid, phase a              */
    uint32_t cycles;        /* analysed cycles                                   */

    uint32_t n_duty_sat;    /* RC steps with over-modulation                     */
} SapfState;

/* ------------------------------------------------------------------------- */
/* Scope: 12 channels x SAPF_SCOPE_N points, one point every `dec` base      */
/* steps, triggered at the start of a grid cycle (or at t = 0).              */
/* ------------------------------------------------------------------------- */
typedef struct {
    float *ch[SAPF_SCOPE_CH];   /* vpcc a,b,c / ig a,b,c / il a,b,c / iff a,b,c  */
    int16_t dec;                /* 1 = 5 us, 4 = 20 us (one cycle), ...          */
    int16_t single;             /* 0: new capture every cycle, 1: one per arm    */
    volatile int16_t arm;       /* single mode: write 1 to capture again         */
    int16_t run, dcnt;
    uint16_t n;
    uint32_t captures;
    float t_start;              /* s  time of the first point of the capture     */
    /* PC only: called every base step (NULL on the board) */
    void (*hook)(const SapfState *s, void *ctx);
    void *ctx;
} SapfScope;

/* ------------------------------------------------------------------------- */
/* Trend: Vdc, Vdc reference, Im and THD, one point every 10 ms.             */
/* After a start the buffer fills from left to right (20 s) and then stops,  */
/* so the whole Vdc profile stays on screen; with roll = 1 it scrolls.       */
/* ------------------------------------------------------------------------- */
typedef struct {
    float *vdc, *vref, *im, *thd;   /* SAPF_TREND_N points each                  */
    int16_t roll;                   /* 0: fill once and hold, 1: scroll          */
    uint16_t n;                     /* points written                            */
    uint16_t div;
    volatile uint16_t fw, fr;       /* FIFO from the interrupt                   */
    float fifo[SAPF_TREND_FIFO][4];
} SapfTrend;

/* presets */
#define SAPF_PRESET_SLX    0    /* exactly the values of PLL_RC.slx              */
#define SAPF_PRESET_TUNED  1    /* redesigned outer loop, exact PWM (default)    */

void sapf_params_preset(SapfParams *p, int16_t preset);
void sapf_init(SapfState *s, const SapfParams *p);
void sapf_step(SapfState *s, const SapfParams *p, SapfScope *sc); /* one Ts (ISR) */
void sapf_meter_update(SapfState *s);                             /* background   */

void sapf_scope_reset(SapfScope *sc);
void sapf_trend_reset(SapfTrend *tr);
void sapf_trend_sample(SapfTrend *tr, const SapfState *s);  /* ISR, every Ts     */
void sapf_trend_update(SapfTrend *tr);                      /* background        */

/* the controller blocks (exported for the block tests in pc_sim/) */
void sapf_block_lpf(SapfState *s, const SapfParams *p, float dt);
void sapf_block_pi(SapfState *s, const SapfParams *p, float dt);
void sapf_block_pll(SapfState *s, const SapfParams *p, float dt);
void sapf_block_rc(SapfState *s, const SapfParams *p);
void sapf_block_pwm_sample(SapfState *s, const SapfParams *p, float m_out[3]);
void sapf_block_pwm_gates(SapfState *s, const SapfParams *p, int16_t j);
float sapf_vdc_ref_at(const SapfParams *p, float t);

#endif /* SAPF_RC_H */
