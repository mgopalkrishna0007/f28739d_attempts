/*
 * sapf_rc.c - PLL + repetitive-controller shunt active power filter
 *             (derived from the Simulink model PLL_RC.slx) and the switched
 *             power-circuit model that runs on the target for processor-in-the-loop.
 *
 * Rates:
 *   base step h = 5 us (powergui / fixed step / PWM Generator Ts of the SLX):
 *       power circuit, PWM comparator
 *   control step Ts = 100 us = carrier period, one sapf_step() call:
 *       sampling, reference, repetitive controller, PWM reference
 *   LPF, PI and PLL: every h with ctrl_at_h = 1 (SLX: PI sample time
 *       inherited, PLL Ts = 5e-6), every Ts with ctrl_at_h = 0 (DSP)
 *
 * Block-by-block map to the Simulink model (see README.md):
 *
 *   SLX block                                   here
 *   ------------------------------------------  ------------------------------
 *   Inverter + DC link / LPF (Butterworth, N=1)  sapf_block_lpf()     h or Ts
 *   Controller / Voltage Regulator (PI)          sapf_block_pi()      h or Ts
 *   Reference Generator / Sinusoidal
 *     Measurement (PLL, Three-Phase)             sapf_block_pll()     h or Ts
 *   Reference Generator / Unity Vector [U]       sapf_block_pll()     h or Ts
 *   Product1..3, Sum4..6 (I* - Iabc), Step1      sapf_step()          at t_k
 *   RC Control / Sum1, FIR1, Delay1 (z^-197),
 *     Delay2 (z^-2), Transfer Fcn Kr(z), Gain1   sapf_block_rc()      at t_k
 *   RC Control / Sum (+ Vpcc), PWM Generator
 *     (three-phase, two-level, SVM, symmetric)   sapf_block_pwm_sample() at t_k
 *                                                sapf_block_pwm_gates()  every h
 *   Universal Bridge + DC LINK Capacitor,
 *   Filter, Line Parameters, AC sources,
 *   Rectified load (diode bridge + R)            plant_outputs(), plant_advance()
 *
 * Power-circuit model (switched: the inverter pole voltages are 0 or Vdc in
 * every 5 us step, so the 10 kHz current ripple is simulated):
 *   Ls dig/dt = vs  - Rs ig  - vpcc          grid branch
 *   Lf dif/dt = vpcc - u - Rf if             filter branch (if: PCC -> inverter)
 *   ig = il + if                             KCL at the PCC
 *   Cdc dVdc/dt = sum_x g_x if_x             DC link, g_x = upper-switch gate
 * With lam = (Ls+Lf) if + Ls il (one state per phase):
 *   dlam/dt = vs - u - Rs il - (Rs+Rf) if,   if = (lam - Ls il)/(Ls+Lf)
 * Diode rectifier with R load: two diodes conduct, I = (v+ - v-)/R. When the
 * free phase passes the conducting one, both conduct (commutation overlap,
 * ~55 us at 13 A): the incoming current grows with
 *   d(i_in)/dt = (v_in - v_out) / (2 Leq),   Leq = Ls Lf/(Ls+Lf),
 * both PCC voltages sit at their average (the notches of the SLX scopes),
 * and the commutation ends when i_in reaches I.
 */
#include <string.h>
#include "sapf_rc.h"

/* ---- maths: TMU instructions on the F28379D, libm on a PC ---------------- */
#define TWO_PI      6.28318530717958647692f
#if defined(__TMS320C28XX_TMU__)
#define SAPF_SINPU(x) __sinpuf32(x)     /* sin(2 pi x) */
#define SAPF_COSPU(x) __cospuf32(x)     /* cos(2 pi x) */
#define SAPF_SQRT(x)  __sqrt(x)
#define SAPF_INLINE   static __inline
#else
#include <math.h>
#define SAPF_SINPU(x) sinf(TWO_PI * (x))
#define SAPF_COSPU(x) cosf(TWO_PI * (x))
#define SAPF_SQRT(x)  sqrtf(x)
#define SAPF_INLINE   static inline
#endif

#define SQRT3_2     0.86602540378443864676f
#define INV_SQRT3   0.57735026918962576451f
#define ONE_THIRD   0.33333333333333333333f
#define VDC_MIN     1.0f        /* V, avoids /0 in the modulator at t = 0 */

SAPF_INLINE float clampf(float x, float lo, float hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

/* 1 - exp(-x) for the small x = wc*h of the LPF (error < x^4/24) */
SAPF_INLINE float one_minus_exp(float x)
{
    return x * (1.0f - 0.5f * x * (1.0f - x * ONE_THIRD));
}

/* ========================================================================= */
/* Parameter presets                                                         */
/* ========================================================================= */
void sapf_params_preset(SapfParams *p, int16_t preset)
{
    /* ---------------- values read from PLL_RC.slx ---------------- */
    p->Vs_pk   = 311.0f;      /* AC Voltage Source: Amplitude                    */
    p->f_grid  = 50.0f;       /* AC Voltage Source: Frequency                    */
    p->Rs      = 10e-3f;      /* Line Parameters: R                              */
    p->Ls      = 10e-6f;      /* Line Parameters: L                              */
    p->Lf      = 2e-3f;       /* Filter: Inductance (BranchType L)               */
    p->Rf      = 1e-3f;       /* Universal Bridge: Ron                           */
    p->Cdc     = 3400e-6f;    /* DC LINK Capacitor                               */
    p->Vdc0    = 750.0f;      /* DC LINK Capacitor: initial voltage              */
    p->Rload   = 40.0f;       /* Rectified load / Series RLC Branch1: R          */
    p->Lload   = 0.0f;        /* Rectified load / Series RLC Branch1: L          */

    p->Ts      = 1e-4f;       /* Rate Transition: 1e-4; carrier 1/fsw = 1e-4     */
    p->h       = 5e-6f;       /* powergui / fixed step / PLL Ts / PWM Ts: 5e-6   */
    p->pwm_exact = 0;         /* PWM Generator sampled at 5 us, as in the SLX    */
    p->ctrl_at_h = 1;         /* PI (inherited) and PLL (Ts = 5e-6) every 5 us   */

    p->Vdc_ref = 900.0f;      /* Controller / Constant1                          */
    p->Kp_vdc  = 5.0f;        /* Voltage Regulator / PI Controller: P            */
    p->Ki_vdc  = 10.0f;       /*                                    I            */
    p->Im_min  = 0.0f;        /* lower saturation limit                          */
    p->Im_max  = 30.0f;       /* upper saturation limit                          */
    p->Im_init = 0.0f;        /* InitialConditionForIntegrator                   */

    /* Vdc reference steps: 900 V 3 s, 1000 V 3 s, 800 V 2 s, 700 V 3 s,
       1100 V 3 s, 900 V 3 s (then 900 V stays). The first 3 s equal the
       SLX (Constant1 = 900 V). Set vref_profile = 0 to use Vdc_ref only.  */
    p->vref_profile = 1;
    p->vref_steps   = 6;
    p->vref_dur[0] = 3.0f;  p->vref_val[0] = 900.0f;
    p->vref_dur[1] = 3.0f;  p->vref_val[1] = 1000.0f;
    p->vref_dur[2] = 2.0f;  p->vref_val[2] = 800.0f;
    p->vref_dur[3] = 3.0f;  p->vref_val[3] = 700.0f;
    p->vref_dur[4] = 3.0f;  p->vref_val[4] = 1100.0f;
    p->vref_dur[5] = 3.0f;  p->vref_val[5] = 900.0f;
    p->vref_dur[6] = 1.0f;  p->vref_val[6] = 900.0f;
    p->vref_dur[7] = 1.0f;  p->vref_val[7] = 900.0f;

    p->lpf_wc  = 100.0f * 3.14159265358979f;  /* LPF: Wlo = 100*pi rad/s, N = 1  */
    p->lpf_start_at_vdc0 = 0;                 /* analog filter starts from 0 V   */

    p->pll_kp  = 0.2f;        /* Sinusoidal Measurement (PLL): Kp_LF             */
    p->pll_ki  = 0.8f;        /*                               Ki_LF             */
    p->pll_f0  = 50.0f;       /*                               F0                */
    p->pll_theta0 = 0.0f;     /*                               Theta0            */
    p->pll_gain_scale = TWO_PI * 50.0f;  /* loop filter in per unit of 2*pi*F0   */

    p->rc_enable_time = 0.1f; /* RC Control / Step1: Time                        */
    p->krc     = -0.7f;       /* RC Control / Gain1                              */
    p->kr_b0   = 20.1050004f; /* Discrete Transfer Fcn: [20.1050004 -20.0950004] */
    p->kr_b1   = -20.0950004f;
    p->q0      = 0.25f;       /* Discrete FIR Filter1: [0.25 0.5 0.25]           */
    p->q1      = 0.5f;
    p->q2      = 0.25f;
    p->rc_l    = 2;           /* Delay2 = 2, Delay1 = 200 - 2 - 1 = 197          */
    p->rc_modified = 0;       /* Delay(199)/FIR2/Gain 2/Sum2 are commented out   */
    p->use_vpcc_ff = 1;       /* RC Control / Sum: RC output + Vpcc              */
    p->ctrl_delay  = 1;       /* the new reference acts one carrier period later.
                                 With this delay the start-up of the Simulink model
                                 is reproduced (Vdc ~1100 V at 0.1 s, Im at 0 from
                                 0.05 s, ~300 A grid current peak); without it Vdc
                                 only reaches ~980 V.                            */

    if (preset == SAPF_PRESET_TUNED) {
        /* Redesigned outer loop (default preset):
           - DC-link PI slowed to a few hertz of bandwidth, integrator started
             at the expected Im, clamping anti-windup kept;
           - capacitor, measurement filter and reference start at the same
             voltage, so there is no start-up transient;
           - LPF, PI and PLL at the 10 kHz sampling rate of the controller;
           - exact PWM switching instants (see pwm_exact).
           The one-period delay (ctrl_delay = 1) is the same as in the Simulink
           model and is what l = 2 was designed for.
           The RC itself (kr, l, q, Kr(z)) is exactly as in the Simulink model. */
        p->Vdc0    = 900.0f;
        p->lpf_start_at_vdc0 = 1;
        p->Kp_vdc  = 0.1f;
        p->Ki_vdc  = 1.0f;
        p->Im_init = 14.0f;   /* = P_load / (1.5*Vs_pk) for the 40 ohm load      */
        p->pwm_exact  = 1;    /* switching instants as a real DSP PWM (10 ns), not
                                 rounded to 5 us: with 10 us pulse steps the RC
                                 alone cannot hold the current (THD 35-80 %)  */
        p->ctrl_at_h  = 0;    /* the whole controller at the sampling rate      */
        p->rc_enable_time = 0.0f;  /* PLL is locked from t = 0, so no reason to wait;
                                      with the inverter on and the RC off, the
                                      sampled feed-forward lags the grid and
                                      charges the DC link                       */
    }
}

/* Vdc reference of the step profile at time t */
float sapf_vdc_ref_at(const SapfParams *p, float t)
{
    int16_t i, n = p->vref_steps;
    float t_end = 0.0f;

    if (!p->vref_profile || n < 1) return p->Vdc_ref;
    if (n > SAPF_PROFILE_MAX) n = SAPF_PROFILE_MAX;
    for (i = 0; i < n; i++) {
        t_end += p->vref_dur[i];
        if (t < t_end) return p->vref_val[i];
    }
    return p->vref_val[n - 1];
}

/* ========================================================================= */
/* Controller blocks                                                         */
/* ========================================================================= */

/* Inverter + DC link / LPF: H(s) = wc/(s + wc), exact for a step-wise input */
SAPF_INLINE void lpf_core(SapfState *s, float a)
{
    s->vdc_f += a * (s->Vdc - s->vdc_f);
}
void sapf_block_lpf(SapfState *s, const SapfParams *p, float dt)
{
    lpf_core(s, one_minus_exp(p->lpf_wc * dt));
}

/* Voltage Regulator: Sum (|-+), discrete PI (parallel, Forward Euler, sample
   time dt), output limits [Im_min, Im_max], clamping anti-windup (Simulink
   PID 1dof): the integrator input is zeroed while the output is saturated
   and the integrator input has the same sign as the saturation excess.     */
SAPF_INLINE void pi_core(SapfState *s, const SapfParams *p, float dt)
{
    float ev = s->vdc_ref_now - s->vdc_f;
    float up = p->Kp_vdc * ev + s->pi_int;
    float excess, ie;

    s->Im = clampf(up, p->Im_min, p->Im_max);
    excess = up - s->Im;
    ie = p->Ki_vdc * ev;
    if ((excess > 0.0f && ie > 0.0f) || (excess < 0.0f && ie < 0.0f)) ie = 0.0f;
    s->pi_int += dt * ie;
}
void sapf_block_pi(SapfState *s, const SapfParams *p, float dt)
{
    pi_core(s, p, dt);
}

/* Sinusoidal Measurement (PLL, Three-Phase) + Unity Vector [U], step dt.
   Synchronous-frame PLL, sine aligned (locks to va = V sin(wt)):
     alpha/beta (amplitude invariant) -> err = sin(phi - theta)
     w = 2 pi F0 + gain_scale * (Kp_LF err + Ki_LF * integral(err))
   U[] belongs to the angle of this step; the angle (kept in cycles) is then
   advanced for the next step (Forward Euler).                              */
SAPF_INLINE void pll_core(SapfState *s, const SapfParams *p, float dt)
{
    float al, be, mag, sth, cth, dpu, f, fmin, fmax;

    al  = (2.0f / 3.0f) * (s->vpcc[0] - 0.5f * s->vpcc[1] - 0.5f * s->vpcc[2]);
    be  = INV_SQRT3 * (s->vpcc[1] - s->vpcc[2]);  /* va = V sin(phi): al = V sin(phi), be = -V cos(phi) */
    mag = SAPF_SQRT(al * al + be * be);
    s->pll_mag = mag;
    sth = SAPF_SINPU(s->pll_ph);
    cth = SAPF_COSPU(s->pll_ph);
    s->pll_err = (al * cth + be * sth) / ((mag > 1.0f) ? mag : 1.0f);
    dpu = p->pll_kp * s->pll_err + s->pll_int;              /* loop filter (PI) */
    s->pll_int += p->pll_ki * dt * s->pll_err;
    f = p->pll_f0 + p->pll_gain_scale * dpu * (1.0f / TWO_PI);
    fmin = 0.5f * p->pll_f0;
    fmax = 1.5f * p->pll_f0;
    s->pll_f = clampf(f, fmin, fmax);

    s->U[0] = sth;                               /* Unity Vector [U] */
    s->U[1] = -0.5f * sth - SQRT3_2 * cth;       /* sin(th - 2pi/3)  */
    s->U[2] = -0.5f * sth + SQRT3_2 * cth;       /* sin(th + 2pi/3)  */

    s->pll_ph += s->pll_f * dt;
    if (s->pll_ph >= 1.0f) s->pll_ph -= 1.0f;
}
void sapf_block_pll(SapfState *s, const SapfParams *p, float dt)
{
    pll_core(s, p, dt);
}

/* RC Control: repetitive controller, input s->ierr[], output s->vrc[]
     x   = e + z^-l tap                                  (Sum1, Delay2 = l)
     s   = q(z) x                         conventional   (Discrete FIR Filter1)
     s   = 2 q(z) x - q(z) z^-(N-1) q(z) x    modified   (Gain 2, Delay 199,
                                                          FIR2, Sum2)
     tap = z^-(N-1-l) s                                  (Delay1 = 197)
     vrc = krc (b0 + b1 z^-1) tap                        (Transfer Fcn, Gain1)
   with q(z) = q0 + q1 z^-1 + q2 z^-2. Loop delay: 1 (FIR) + 197 + 2 = N.
   Delay1 and Delay2 share one ring buffer of length N: s[k-D] sits at
   index (w + N - D) mod N, where w is the slot of the oldest sample.     */
void sapf_block_rc(SapfState *s, const SapfParams *p)
{
    int16_t x, N = s->N, L = p->rc_l, w_idx, i_fb, i_tap;

    if (L < 0) L = 0;
    if (L > N - 2) L = N - 2;
    w_idx = s->rc_w;
    i_fb  = (int16_t)(w_idx + 1);                /* D = N-1   : Delay2 output */
    if (i_fb >= N) i_fb -= N;
    i_tap = (int16_t)(w_idx + 1 + L);            /* D = N-1-l : Delay1 output */
    if (i_tap >= N) i_tap -= N;
    for (x = 0; x < 3; x++) {
        float fb  = s->rc_s[i_fb][x];
        float tap = s->rc_s[i_tap][x];
        float xin, q1v, sv;

        s->vrc[x] = p->krc * (p->kr_b0 * tap + p->kr_b1 * s->tf_prev[x]);
        s->tf_prev[x] = tap;

        xin = s->ierr[x] + fb;
        q1v = p->q0 * xin + p->q1 * s->fir1_x1[x] + p->q2 * s->fir1_x2[x];
        s->fir1_x2[x] = s->fir1_x1[x];
        s->fir1_x1[x] = xin;

        if (p->rc_modified) {
            float d1 = s->rc_q1[i_fb][x];        /* q1(k - (N-1)) */
            float q2v = p->q0 * d1 + p->q1 * s->fir2_x1[x] + p->q2 * s->fir2_x2[x];
            s->fir2_x2[x] = s->fir2_x1[x];
            s->fir2_x1[x] = d1;
            s->rc_q1[w_idx][x] = q1v;
            sv = 2.0f * q1v - q2v;
        } else {
            sv = q1v;
        }
        s->rc_s[w_idx][x] = sv;
    }
    w_idx++;
    if (w_idx >= N) w_idx = 0;
    s->rc_w = w_idx;
}

/* RC Control / Sum (+ Vpcc) and PWM Generator (Three-phase, Two-level, SVM,
   symmetric sampling): once per carrier period the reference is sampled and
   normalised, m = vref/(Vdc_f/2), and the min-max zero sequence is added. */
void sapf_block_pwm_sample(SapfState *s, const SapfParams *p, float m_out[3])
{
    float m[3], mmax, mmin, v0, half;
    int16_t x;

    half = 0.5f * ((s->vdc_f > VDC_MIN) ? s->vdc_f : VDC_MIN);
    for (x = 0; x < 3; x++) {
        s->vref[x] = s->vrc[x] + (p->use_vpcc_ff ? s->vpcc[x] : 0.0f);
        m[x] = s->vref[x] / half;
    }
    mmax = m[0]; mmin = m[0];
    for (x = 1; x < 3; x++) {
        if (m[x] > mmax) mmax = m[x];
        if (m[x] < mmin) mmin = m[x];
    }
    v0 = -0.5f * (mmax + mmin);
    for (x = 0; x < 3; x++) m_out[x] = m[x] + v0;
    if (mmax + v0 > 1.0f || mmin + v0 < -1.0f) s->n_duty_sat++;
}

/* PWM Generator gates for base step j of the carrier period (t = t_k + j h).
   Carrier: triangle, +1 at t_k, -1 at t_k + Ts/2 (the reference is sampled
   in the middle of the off-time); the upper switch is on while m > carrier.
   pwm_exact = 0: carrier and comparison evaluated once per base step, like
                  a discrete PWM Generator with sample time h;
   pwm_exact = 1: on-fraction of the step from the exact crossing instants. */
SAPF_INLINE void pwm_gates_core(SapfState *s, int16_t exact, float tau, float dtau, float idtau)
{
    int16_t x;
    if (!exact) {
        float c = (tau <= 0.5f) ? 1.0f - 4.0f * tau : -3.0f + 4.0f * tau;
        for (x = 0; x < 3; x++) {
            s->gate[x] = (s->m[x] > c) ? 1 : 0;
            s->gfrac[x] = (float)s->gate[x];
        }
    } else {
        float t1 = tau + dtau;
        for (x = 0; x < 3; x++) {
            float mm = clampf(s->m[x], -1.0f, 1.0f);
            float on0 = 0.25f * (1.0f - mm), on1 = 1.0f - on0;
            float a = (tau > on0) ? tau : on0;
            float b = (t1 < on1) ? t1 : on1;
            float fr = (b > a) ? (b - a) * idtau : 0.0f;
            s->gfrac[x] = fr;
            s->gate[x] = (fr > 0.5f) ? 1 : 0;
        }
    }
}
void sapf_block_pwm_gates(SapfState *s, const SapfParams *p, int16_t j)
{
    float dtau = p->h / p->Ts;
    pwm_gates_core(s, p->pwm_exact, (float)j * dtau, dtau, p->Ts / p->h);
}

/* ========================================================================= */
/* Power circuit                                                             */
/* ========================================================================= */

/* outputs at the present base step (from the states) */
SAPF_INLINE void plant_outputs(SapfState *s, const SapfParams *p, float sn, float cs,
                               float kLf, float kLs, float iLsum, float iR)
{
    float vplus, vminus, I;
    int16_t x, third;

    s->vs[0] = p->Vs_pk * sn;
    s->vs[1] = p->Vs_pk * (-0.5f * sn - SQRT3_2 * cs);
    s->vs[2] = -s->vs[0] - s->vs[1];

    /* PCC voltage without the rectifier di/dt term: inductive divider between
       the grid and the inverter (resistive drops from the previous step) */
    for (x = 0; x < 3; x++)
        s->vhat[x] = kLf * (s->vs[x] - p->Rs * s->ig[x]) + kLs * (s->u[x] + p->Rf * s->iff[x]);

    /* rectifier: the free phase starts a commutation when it passes the
       phase on the + rail (or on the - rail) */
    third = (int16_t)(3 - s->bp - s->bm);
    if (s->com == 0) {
        if (s->vhat[third] > s->vhat[s->bp])      { s->com = 1;  s->qc = third; s->cc = 0.0f; }
        else if (s->vhat[third] < s->vhat[s->bm]) { s->com = -1; s->qc = third; s->cc = 0.0f; }
    }
    vplus  = (s->com == 1)  ? 0.5f * (s->vhat[s->bp] + s->vhat[s->qc]) : s->vhat[s->bp];
    vminus = (s->com == -1) ? 0.5f * (s->vhat[s->bm] + s->vhat[s->qc]) : s->vhat[s->bm];
    if (p->Lload > 0.0f)        I = s->id;
    else                        I = (vplus - vminus) * iR;
    if (I < 0.0f) I = 0.0f;

    if (s->com != 0 && s->cc >= I) {         /* commutation finished */
        if (s->com == 1) s->bp = s->qc; else s->bm = s->qc;
        s->com = 0;
        s->cc = 0.0f;
        vplus = s->vhat[s->bp];
        vminus = s->vhat[s->bm];
        if (p->Lload <= 0.0f) I = (vplus - vminus) * iR;
        if (I < 0.0f) I = 0.0f;
    }
    s->idc = I;

    s->il[0] = s->il[1] = s->il[2] = 0.0f;
    for (x = 0; x < 3; x++) s->vpcc[x] = s->vhat[x];
    if (s->com == 1) {
        s->il[s->bp] = I - s->cc;
        s->il[s->qc] = s->cc;
        s->il[s->bm] = -I;
        s->vpcc[s->bp] = s->vpcc[s->qc] = vplus;
    } else if (s->com == -1) {
        s->il[s->bp] = I;
        s->il[s->bm] = -(I - s->cc);
        s->il[s->qc] = -s->cc;
        s->vpcc[s->bm] = s->vpcc[s->qc] = vminus;
    } else {
        s->il[s->bp] = I;
        s->il[s->bm] = -I;
    }

    for (x = 0; x < 3; x++) {
        s->iff[x] = (s->lam[x] - p->Ls * s->il[x]) * iLsum;
        s->ig[x]  = s->il[x] + s->iff[x];
    }
}

/* advance the states from t_n to t_n + h with the gates of this step */
SAPF_INLINE void plant_advance(SapfState *s, const SapfParams *p, float sn, float cs,
                               float iLsum, float k2L, float hC, float wvh, float dph)
{
    const float h = p->h;
    float gm, u[3], dl[3], dlm, idc, d0, d1, vmid[3];
    int16_t x;

    gm = (s->gfrac[0] + s->gfrac[1] + s->gfrac[2]) * ONE_THIRD;
    for (x = 0; x < 3; x++)                       /* 3-wire: no common mode */
        u[x] = (s->gfrac[x] - gm) * s->Vdc;

    /* source voltage in the middle of the step */
    d0 = wvh * cs;
    d1 = wvh * (-0.5f * cs + SQRT3_2 * sn);
    vmid[0] = s->vs[0] + d0;
    vmid[1] = s->vs[1] + d1;
    vmid[2] = s->vs[2] - d0 - d1;

    for (x = 0; x < 3; x++)
        dl[x] = h * (vmid[x] - u[x] - p->Rs * s->il[x] - (p->Rs + p->Rf) * s->iff[x]);
    dlm = (dl[0] + dl[1] + dl[2]) * ONE_THIRD;
    for (x = 0; x < 3; x++) dl[x] -= dlm;         /* keep sum(if) = 0 exactly */

    /* DC link: current into the + rail = sum g_x * if_x (if at mid-step) */
    idc = 0.0f;
    for (x = 0; x < 3; x++)
        idc += s->gfrac[x] * (s->iff[x] + 0.5f * dl[x] * iLsum);
    s->Vdc += hC * idc;

    for (x = 0; x < 3; x++) {
        s->lam[x] += dl[x];
        s->u[x] = u[x];
    }

    /* rectifier commutation current */
    if (s->com == 1) {
        s->cc += k2L * (s->vhat[s->qc] - s->vhat[s->bp]);
        if (s->cc < 0.0f) { s->cc = 0.0f; s->com = 0; }
    } else if (s->com == -1) {
        s->cc += k2L * (s->vhat[s->bm] - s->vhat[s->qc]);
        if (s->cc < 0.0f) { s->cc = 0.0f; s->com = 0; }
    }

    /* optional DC-side inductance of the rectifier load */
    if (p->Lload > 0.0f) {
        float vp = s->vpcc[s->bp];               /* rail voltages (also during */
        float vn = s->vpcc[s->bm];               /* a commutation)             */
        s->id += h * (vp - vn - p->Rload * s->id) / p->Lload;
        if (s->id < 0.0f) s->id = 0.0f;
    }

    /* grid phase = phase at the start of the cycle + (steps since) * dph:
       no accumulated rounding, exactly 4000 steps per 50 Hz cycle */
    if (dph != s->ph_dph) {                      /* f_grid changed: rebase */
        s->ph_r = s->ph_grid;
        s->ph_m = 0;
        s->ph_dph = dph;
    }
    s->ph_m++;
    s->ph_grid = s->ph_r + (float)s->ph_m * dph;
    s->wrapped = 0;
    if (s->ph_grid >= 1.0f) {
        s->ph_grid -= 1.0f;
        s->ph_r = s->ph_grid;
        s->ph_m = 0;
        s->wrapped = 1;
    }
}

/* ========================================================================= */
/* Initialisation                                                            */
/* ========================================================================= */
void sapf_init(SapfState *s, const SapfParams *p)
{
    float Lsum, kLf, vd, mm[3], mmax, mmin, v0;
    int16_t x;

    memset(s, 0, sizeof(*s));

    s->N = (int16_t)(1.0f / (p->pll_f0 * p->Ts) + 0.5f);
    if (s->N > SAPF_NMAX) s->N = SAPF_NMAX;
    if (s->N < 8) s->N = 8;
    s->nsub = (int16_t)(p->Ts / p->h + 0.5f);
    if (s->nsub > SAPF_SUBMAX) s->nsub = SAPF_SUBMAX;
    if (s->nsub < 1) s->nsub = 1;
    for (x = 0; x < s->N; x++) {
        float ph = (float)x / (float)s->N;
        s->sin_tab[x] = SAPF_SINPU(ph);
        s->cos_tab[x] = SAPF_COSPU(ph);
    }
    s->cyc_ready = -1;

    /* power circuit at t = 0: filter current 0, rectifier conducting */
    s->Vdc = p->Vdc0;
    s->ph_grid = 0.0f;
    s->ph_r = 0.0f;
    s->ph_m = 0;
    s->ph_dph = p->f_grid * p->h;
    s->vs[0] = 0.0f;
    s->vs[1] = -SQRT3_2 * p->Vs_pk;
    s->vs[2] =  SQRT3_2 * p->Vs_pk;
    Lsum = p->Ls + p->Lf;
    kLf = p->Lf / Lsum;
    for (x = 0; x < 3; x++) s->vhat[x] = kLf * s->vs[x];
    s->bp = 2;                                     /* vc is the highest at t = 0 */
    s->bm = 1;                                     /* vb is the lowest           */
    if (p->Lload <= 0.0f && p->Rload > 0.0f) {
        float I = (s->vhat[2] - s->vhat[1]) / p->Rload;
        s->lam[2] =  p->Ls * I;                    /* lam = (Ls+Lf)*if + Ls*il   */
        s->lam[1] = -p->Ls * I;
    }

    /* controller */
    s->vdc_ref_now = sapf_vdc_ref_at(p, 0.0f);
    s->vdc_f   = p->lpf_start_at_vdc0 ? p->Vdc0 : 0.0f;
    s->pi_int  = p->Im_init;
    s->Im      = p->Im_init;
    s->pll_ph  = p->pll_theta0 * (1.0f / TWO_PI);
    while (s->pll_ph >= 1.0f) s->pll_ph -= 1.0f;
    while (s->pll_ph < 0.0f)  s->pll_ph += 1.0f;
    s->pll_th  = TWO_PI * s->pll_ph;
    s->pll_f   = p->pll_f0;

    /* modulation of the "previous" period (ctrl_delay = 1): plain feed-forward */
    vd = 0.5f * ((p->Vdc0 > VDC_MIN) ? p->Vdc0 : VDC_MIN);
    for (x = 0; x < 3; x++) mm[x] = s->vs[x] / vd;
    mmax = mm[0]; mmin = mm[0];
    for (x = 1; x < 3; x++) { if (mm[x] > mmax) mmax = mm[x]; if (mm[x] < mmin) mmin = mm[x]; }
    v0 = -0.5f * (mmax + mmin);
    for (x = 0; x < 3; x++) {
        s->m_hold[x] = mm[x] + v0;
        s->m[x] = s->m_hold[x];
    }
}

/* ========================================================================= */
/* Metering                                                                  */
/* ========================================================================= */
static void meter_store(SapfState *s)              /* ISR part: copy samples */
{
    int16_t n = s->cyc_n, b = s->cyc_fill;

    s->cyc_buf[b][0][n] = s->smp_ig[0];
    s->cyc_buf[b][1][n] = s->smp_ig[1];
    s->cyc_buf[b][2][n] = s->smp_ig[2];
    s->cyc_buf[b][3][n] = s->smp_il[0];
    s->cyc_buf[b][4][n] = s->smp_vpcc[0];
    if (++s->cyc_n >= s->N) {
        s->cyc_n = 0;
        if (s->cyc_ready < 0) {          /* previous cycle analysed: hand over */
            s->cyc_ready = b;
            s->cyc_fill = (int16_t)(b ^ 1);
        }                                /* else: overwrite (skip one cycle)   */
    }
}

/* Background part: DFT of the last complete cycle (rectangular window over
   exactly one period, so every harmonic falls on a bin). */
void sapf_meter_update(SapfState *s)
{
    int16_t b = s->cyc_ready, N = s->N, j, h, n, idx, hmax;
    float invN, res[4][3];

    if (b < 0) return;
    invN = 1.0f / (float)N;
    hmax = SAPF_THD_HMAX;
    if (hmax > N / 2 - 1) hmax = N / 2 - 1;

    for (j = 0; j < 4; j++) {
        const float *x = s->cyc_buf[b][j];
        float ms = 0.0f, a1 = 0.0f, hsum = 0.0f;
        for (n = 0; n < N; n++) ms += x[n] * x[n];
        for (h = 1; h <= hmax; h++) {
            float re = 0.0f, im = 0.0f, a2;
            idx = 0;
            for (n = 0; n < N; n++) {
                re += x[n] * s->cos_tab[idx];
                im += x[n] * s->sin_tab[idx];
                idx += h;
                if (idx >= N) idx -= N;
            }
            a2 = 4.0f * invN * invN * (re * re + im * im);   /* (peak amplitude)^2 */
            if (h == 1) a1 = SAPF_SQRT(a2);
            else        hsum += a2;
        }
        res[j][0] = (a1 > 1e-3f) ? 100.0f * SAPF_SQRT(hsum) / a1 : 0.0f;
        res[j][1] = SAPF_SQRT(ms * invN);
        res[j][2] = a1;
    }
    s->thd_ig[0] = res[0][0]; s->thd_ig[1] = res[1][0]; s->thd_ig[2] = res[2][0];
    s->thd_il    = res[3][0];
    s->ig_rms[0] = res[0][1]; s->ig_rms[1] = res[1][1]; s->ig_rms[2] = res[2][1];
    s->il_rms    = res[3][1];
    s->ig1_pk    = res[0][2];
    {
        const float *v = s->cyc_buf[b][4], *i = s->cyc_buf[b][0];
        float pw = 0.0f, v2 = 0.0f, den;
        for (n = 0; n < N; n++) { pw += v[n] * i[n]; v2 += v[n] * v[n]; }
        den = SAPF_SQRT(v2 * invN) * res[0][1];
        s->pf_grid = (den > 1e-3f) ? pw * invN / den : 0.0f;
    }
    s->cycles++;
    s->cyc_ready = -1;
}

/* ========================================================================= */
/* Scope and trend buffers                                                   */
/* ========================================================================= */
void sapf_scope_reset(SapfScope *sc)
{
    int16_t c;
    uint16_t n;
    for (c = 0; c < SAPF_SCOPE_CH; c++)
        if (sc->ch[c]) for (n = 0; n < SAPF_SCOPE_N; n++) sc->ch[c][n] = 0.0f;
    sc->run = 0;
    sc->dcnt = 0;
    sc->n = 0;
    sc->captures = 0;
}

SAPF_INLINE void scope_sample(SapfScope *sc, const SapfState *s, float t_now)
{
    if (!sc->run) {
        if ((s->wrapped || s->nb == 0) && (!sc->single || sc->arm)) {
            sc->run = 1;
            sc->n = 0;
            sc->dcnt = 0;
            sc->arm = 0;
            sc->t_start = t_now;
        }
    }
    if (sc->run) {
        if (sc->dcnt == 0) {
            uint16_t n = sc->n;
            sc->ch[0][n]  = s->vpcc[0]; sc->ch[1][n]  = s->vpcc[1]; sc->ch[2][n]  = s->vpcc[2];
            sc->ch[3][n]  = s->ig[0];   sc->ch[4][n]  = s->ig[1];   sc->ch[5][n]  = s->ig[2];
            sc->ch[6][n]  = s->il[0];   sc->ch[7][n]  = s->il[1];   sc->ch[8][n]  = s->il[2];
            sc->ch[9][n]  = s->iff[0];  sc->ch[10][n] = s->iff[1];  sc->ch[11][n] = s->iff[2];
            if (++sc->n >= SAPF_SCOPE_N) { sc->run = 0; sc->captures++; }
        }
        if (++sc->dcnt >= ((sc->dec > 0) ? sc->dec : 1)) sc->dcnt = 0;
    }
}

void sapf_trend_reset(SapfTrend *tr)
{
    uint16_t n;
    for (n = 0; n < SAPF_TREND_N; n++)
        tr->vdc[n] = tr->vref[n] = tr->im[n] = tr->thd[n] = 0.0f;
    tr->n = 0;
    tr->div = 0;
    tr->fw = tr->fr = 0;
}

void sapf_trend_sample(SapfTrend *tr, const SapfState *s)      /* every Ts */
{
    if (tr->div == 0) {
        uint16_t w = tr->fw, nw = (uint16_t)((w + 1) % SAPF_TREND_FIFO);
        if (nw != tr->fr) {                       /* drop the point if full */
            tr->fifo[w][0] = s->smp_Vdc;
            tr->fifo[w][1] = s->vdc_ref_now;
            tr->fifo[w][2] = s->Im;
            tr->fifo[w][3] = s->thd_ig[0];
            tr->fw = nw;
        }
    }
    if (++tr->div >= SAPF_TREND_DEC) tr->div = 0;
}

void sapf_trend_update(SapfTrend *tr)                          /* background */
{
    while (tr->fr != tr->fw) {
        const float *f = tr->fifo[tr->fr];
        if (tr->n < SAPF_TREND_N) {
            uint16_t n = tr->n;
            tr->vdc[n] = f[0]; tr->vref[n] = f[1]; tr->im[n] = f[2]; tr->thd[n] = f[3];
            tr->n++;
        } else if (tr->roll) {
            const uint16_t L = SAPF_TREND_N - 1;
            memmove(tr->vdc,  tr->vdc + 1,  L * sizeof(float));
            memmove(tr->vref, tr->vref + 1, L * sizeof(float));
            memmove(tr->im,   tr->im + 1,   L * sizeof(float));
            memmove(tr->thd,  tr->thd + 1,  L * sizeof(float));
            tr->vdc[L] = f[0]; tr->vref[L] = f[1]; tr->im[L] = f[2]; tr->thd[L] = f[3];
        }
        tr->fr = (uint16_t)((tr->fr + 1) % SAPF_TREND_FIFO);
    }
}

/* ========================================================================= */
/* One RC step = nsub base steps                                             */
/* ========================================================================= */
void sapf_step(SapfState *s, const SapfParams *p, SapfScope *sc)
{
    const float h = p->h;
    const int16_t nsub = s->nsub;
    const float Lsum = p->Ls + p->Lf;
    const float iLsum = 1.0f / Lsum;
    const float kLf = p->Lf * iLsum, kLs = p->Ls * iLsum;
    const float Leq = p->Ls * p->Lf * iLsum;
    const float k2L = h / (2.0f * Leq);
    const float a_lpf = one_minus_exp(p->lpf_wc * (p->ctrl_at_h ? h : p->Ts));
    const float hC = h / p->Cdc;
    const float iR = (p->Rload > 0.0f) ? 1.0f / p->Rload : 0.0f;
    const float dph = p->f_grid * h;
    const float wvh = 0.5f * h * TWO_PI * p->f_grid * p->Vs_pk;
    const float dtau = h / p->Ts;
    const float idtau = p->Ts / h;
    const uint32_t k_en = (uint32_t)(p->rc_enable_time / p->Ts + 0.5f);
    int16_t j, x;

    s->vdc_ref_now = sapf_vdc_ref_at(p, s->t);

    for (j = 0; j < nsub; j++) {
        float sn = SAPF_SINPU(s->ph_grid), cs = SAPF_COSPU(s->ph_grid);

        plant_outputs(s, p, sn, cs, kLf, kLs, iLsum, iR);

        if (p->ctrl_at_h) {              /* SLX: these blocks run every h */
            lpf_core(s, a_lpf);
            pi_core(s, p, h);
            pll_core(s, p, h);
        }

        if (j == 0) {
            float mnew[3];
            if (!p->ctrl_at_h) {         /* DSP: once per carrier period, on
                                            the same samples as the RC      */
                lpf_core(s, a_lpf);
                pi_core(s, p, p->Ts);
                pll_core(s, p, p->Ts);
            }
            /* sample for the RC, the meter and the logs (carrier peak) */
            for (x = 0; x < 3; x++) {
                s->smp_vpcc[x] = s->vpcc[x];
                s->smp_ig[x]   = s->ig[x];
                s->smp_il[x]   = s->il[x];
                s->smp_iff[x]  = s->iff[x];
            }
            s->smp_Vdc = s->Vdc;

            /* Reference Generator: I* = Im*U, I* - Iabc, Step1 */
            s->rc_on = (s->k >= k_en) ? 1 : 0;
            for (x = 0; x < 3; x++) {
                s->istar[x] = s->Im * s->U[x];
                s->ierr[x]  = s->rc_on ? (s->istar[x] - s->ig[x]) : 0.0f;
            }
            sapf_block_rc(s, p);
            sapf_block_pwm_sample(s, p, mnew);
            for (x = 0; x < 3; x++) {
                if (p->ctrl_delay) { s->m[x] = s->m_hold[x]; s->m_hold[x] = mnew[x]; }
                else               { s->m[x] = mnew[x]; }
                s->duty[x] = clampf(0.5f * (1.0f + s->m[x]), 0.0f, 1.0f);
            }
            meter_store(s);
        }

        if (sc) {
            scope_sample(sc, s, s->t + (float)j * h);
            if (sc->hook) sc->hook(s, sc->ctx);
        }

        pwm_gates_core(s, p->pwm_exact, (float)j * dtau, dtau, idtau);
        plant_advance(s, p, sn, cs, iLsum, k2L, hC, wvh, dph);
        s->nb++;
    }

    s->pll_th = TWO_PI * s->pll_ph;
    s->k++;
    s->t = (float)s->k * p->Ts;
}
