/*
 * sapf_rc.c - PLL + repetitive-controller shunt active power filter
 *             (C version of PLL_RC.slx) and the power-circuit model that
 *             replaces the SimPowerSystems part for processor-in-the-loop.
 *
 * Block-by-block map to the Simulink model (see README.md, section 3):
 *
 *   SLX block                                   here
 *   ------------------------------------------  ------------------------------
 *   Inverter + DC link / LPF (Butterworth, N=1)  sapf_block_lpf()   -> vdc_f
 *   Controller / Voltage Regulator (PI)          sapf_block_pi()    -> Im
 *   Reference Generator / Sinusoidal
 *     Measurement (PLL, Three-Phase)             sapf_block_pll()   -> pll_*
 *   Reference Generator / Unity Vector [U]       sapf_block_pll()   -> U[]
 *   Product1..3, Sum4..6 (I* - Iabc)             controller_step()  -> ierr[]
 *   RC Control / Step1 x error                   controller_step()  -> rc_on
 *   RC Control / Sum1, FIR1, Delay1 (z^-197),
 *     Delay2 (z^-2), Transfer Fcn Kr(z), Gain1   sapf_block_rc()    -> vrc[]
 *   RC Control / Sum (+ Vpcc), PWM Generator
 *     (three-phase, two-level, SVM)              sapf_block_pwm()   -> duty[]
 *   Universal Bridge + DC LINK Capacitor,
 *   Filter, Line Parameters, AC sources,
 *   Rectified load (diode bridge + R)            plant_measure(), plant_advance()
 *
 * Power-circuit model (averaged over one PWM period, exact at the sampling
 * instants of a symmetric PWM):
 *   Ls dig/dt = vs  - Rs ig  - vpcc          grid branch
 *   Lf dif/dt = vpcc - u - Rf if             filter branch (if: PCC -> inverter)
 *   ig = il + if                             KCL at the PCC
 *   il = diode bridge (instantaneous commutation) feeding Rload (+ Lload)
 *   Cdc dVdc/dt = sum_x d_x if_x             DC link
 * The line inductance (10 uH) is tiny compared with Lf (2 mH); eliminating the
 * PCC voltage gives one state per phase, lam = (Ls+Lf) if + Ls il, which stays
 * continuous when the rectifier commutates:
 *   dlam/dt = vs - u - Rs il - (Rs+Rf) if
 */
#include <string.h>
#include "sapf_rc.h"

/* ---- maths: TMU instructions on the F28379D, libm on a PC ---------------- */
#if defined(__TMS320C28XX_TMU__)
#define SAPF_SIN(x)   __sin(x)
#define SAPF_COS(x)   __cos(x)
#define SAPF_SQRT(x)  __sqrt(x)
#else
#include <math.h>
#define SAPF_SIN(x)   sinf(x)
#define SAPF_COS(x)   cosf(x)
#define SAPF_SQRT(x)  sqrtf(x)
#endif

#define TWO_PI      6.28318530717958647692f
#define SQRT3_2     0.86602540378443864676f
#define INV_SQRT3   0.57735026918962576451f
#define VDC_MIN     1.0f        /* V, avoids /0 in the modulator at t = 0 */

static float clampf(float x, float lo, float hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

/* phase voltages of the source for a grid phase ph (cycles):
   a = 0 deg, b = -120 deg, c = +120 deg (AC Voltage Source, 1, 2) */
static void grid_voltages(float ph, float Vpk, float v[3])
{
    float th = TWO_PI * ph;
    float sn = SAPF_SIN(th);
    float cs = SAPF_COS(th);
    v[0] = Vpk * sn;
    v[1] = Vpk * (-0.5f * sn - SQRT3_2 * cs);
    v[2] = -v[0] - v[1];
}

/* index of the largest / smallest of three values */
static void max_min3(const float v[3], int16_t *imax, int16_t *imin)
{
    int16_t a = 0, b = 0, x;
    for (x = 1; x < 3; x++) {
        if (v[x] > v[a]) a = x;
        if (v[x] < v[b]) b = x;
    }
    *imax = a;
    *imin = b;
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

    p->Ts      = 1e-4f;       /* RC rate (Rate Transition: 1e-4)                 */

    p->Vdc_ref = 900.0f;      /* Controller / Constant1                          */
    p->Kp_vdc  = 5.0f;        /* Voltage Regulator / PI Controller: P            */
    p->Ki_vdc  = 10.0f;       /*                                    I            */
    p->Im_min  = 0.0f;        /* lower saturation limit                          */
    p->Im_max  = 30.0f;       /* upper saturation limit                          */
    p->Im_init = 0.0f;        /* InitialConditionForIntegrator                   */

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
    p->ctrl_delay  = 0;       /* Simulink: PWM samples the new reference at t_k  */

    if (preset == SAPF_PRESET_TUNED) {
        /* Section 6.7 of the report ("planned tuning"):
           - DC-link PI slowed to a few hertz of bandwidth, integrator started
             at the expected Im, clamping anti-windup kept;
           - capacitor, measurement filter and reference start at the same
             voltage, so there is no start-up transient.
           The RC itself (kr, l, q, Kr(z)) is left exactly as in the SLX.     */
        p->Vdc0    = 900.0f;
        p->lpf_start_at_vdc0 = 1;
        p->Kp_vdc  = 0.1f;
        p->Ki_vdc  = 1.0f;
        p->Im_init = 14.0f;   /* = P_load / (1.5*Vs_pk) for the 40 ohm load      */
        p->ctrl_delay = 1;    /* the delay that l = 2 was designed for           */
        p->rc_enable_time = 0.0f;  /* PLL is locked from t = 0, so no reason to wait;
                                      with the inverter on and the RC off, the
                                      sampled feed-forward lags the grid and
                                      charges the DC link (to ~1250 V by 0.1 s) */
    }
}

/* ========================================================================= */
/* Initialisation                                                            */
/* ========================================================================= */
void sapf_init(SapfState *s, const SapfParams *p)
{
    float Lsum, vhat[3], vd;
    int16_t x, imax, imin;

    memset(s, 0, sizeof(*s));

    s->N = (int16_t)(1.0f / (p->pll_f0 * p->Ts) + 0.5f);
    if (s->N > SAPF_NMAX) s->N = SAPF_NMAX;
    if (s->N < 8) s->N = 8;
    for (x = 0; x < s->N; x++) {
        float th = TWO_PI * (float)x / (float)s->N;
        s->sin_tab[x] = SAPF_SIN(th);
        s->cos_tab[x] = SAPF_COS(th);
    }
    s->cyc_ready = -1;

    /* plant */
    s->Vdc = p->Vdc0;
    s->ph_grid = 0.0f;
    grid_voltages(0.0f, p->Vs_pk, s->vs);
    Lsum = p->Ls + p->Lf;
    for (x = 0; x < 3; x++) vhat[x] = p->Lf * s->vs[x] / Lsum;
    max_min3(vhat, &imax, &imin);
    if (p->Lload <= 0.0f) {         /* pure R load: current flows from t = 0 */
        float I = (vhat[imax] - vhat[imin]) / p->Rload;
        s->lam[imax] = p->Ls * I;   /* lam = (Ls+Lf)*if + Ls*il with if = 0  */
        s->lam[imin] = -p->Ls * I;
    }

    /* controller */
    s->vdc_f   = p->lpf_start_at_vdc0 ? p->Vdc0 : 0.0f;
    s->pi_int  = p->Im_init;
    s->Im      = p->Im_init;
    s->pll_th  = p->pll_theta0;
    while (s->pll_th >= TWO_PI) s->pll_th -= TWO_PI;
    while (s->pll_th < 0.0f)    s->pll_th += TWO_PI;
    s->pll_f   = p->pll_f0;

    /* duty of the "previous" period for ctrl_delay = 1: plain feed-forward */
    vd = (p->Vdc0 > VDC_MIN) ? p->Vdc0 : VDC_MIN;
    for (x = 0; x < 3; x++) {
        s->duty_hold[x] = clampf(0.5f + s->vs[x] / vd, 0.0f, 1.0f);
        s->duty[x] = s->duty_hold[x];
    }
}

/* ========================================================================= */
/* Power circuit: outputs at t_k                                             */
/* ========================================================================= */
static void plant_measure(SapfState *s, const SapfParams *p)
{
    float Lsum = p->Ls + p->Lf;
    float vhat[3], I;
    int16_t x, imax, imin;

    grid_voltages(s->ph_grid, p->Vs_pk, s->vs);

    /* PCC voltage without the (sub-volt) resistive drops: inductive divider */
    for (x = 0; x < 3; x++)
        vhat[x] = (p->Lf * s->vs[x] + p->Ls * s->u_prev[x]) / Lsum;

    /* diode bridge: conducts from the highest to the lowest phase */
    max_min3(vhat, &imax, &imin);
    if (p->Lload > 0.0f) I = s->id;
    else                 I = (vhat[imax] - vhat[imin]) / p->Rload;
    s->il[0] = s->il[1] = s->il[2] = 0.0f;
    s->il[imax] =  I;
    s->il[imin] = -I;

    for (x = 0; x < 3; x++) {
        s->iff[x]  = (s->lam[x] - p->Ls * s->il[x]) / Lsum;
        s->ig[x]   = s->il[x] + s->iff[x];
        s->vpcc[x] = (p->Lf * (s->vs[x] - p->Rs * s->ig[x])
                    + p->Ls * (s->u_prev[x] + p->Rf * s->iff[x])) / Lsum;
    }
}

/* ========================================================================= */
/* Power circuit: advance from t_k to t_k + Ts with duty_applied             */
/* ========================================================================= */
static void plant_advance(SapfState *s, const SapfParams *p)
{
    float Lsum = p->Ls + p->Lf;
    float dmean, u[3], vs1[3], dl[3], dlm, idc, ph1;
    int16_t x;

    dmean = (s->duty_applied[0] + s->duty_applied[1] + s->duty_applied[2]) * (1.0f / 3.0f);
    for (x = 0; x < 3; x++)                       /* 3-wire: no common mode */
        u[x] = (s->duty_applied[x] - dmean) * s->Vdc;

    ph1 = s->ph_grid + p->f_grid * p->Ts;
    if (ph1 >= 1.0f) ph1 -= 1.0f;
    grid_voltages(ph1, p->Vs_pk, vs1);

    for (x = 0; x < 3; x++)
        dl[x] = p->Ts * (0.5f * (s->vs[x] + vs1[x]) - u[x]
                         - p->Rs * s->il[x] - (p->Rs + p->Rf) * s->iff[x]);
    dlm = (dl[0] + dl[1] + dl[2]) * (1.0f / 3.0f);
    for (x = 0; x < 3; x++) dl[x] -= dlm;         /* keep sum(if) = 0 exactly */

    /* DC link: current into the + rail = sum d_x * if_x (if at mid-period) */
    idc = 0.0f;
    for (x = 0; x < 3; x++)
        idc += s->duty_applied[x] * (s->iff[x] + 0.5f * dl[x] / Lsum);
    s->Vdc += p->Ts * idc / p->Cdc;

    for (x = 0; x < 3; x++) {
        s->lam[x] += dl[x];
        s->u_prev[x] = u[x];
    }

    /* optional DC-side inductance of the rectifier load */
    if (p->Lload > 0.0f) {
        int16_t imax, imin;
        float vb;
        max_min3(s->vpcc, &imax, &imin);
        vb = s->vpcc[imax] - s->vpcc[imin];
        s->id += p->Ts * (vb - p->Rload * s->id) / p->Lload;
        if (s->id < 0.0f) s->id = 0.0f;
    }

    s->ph_grid = ph1;
}

/* ========================================================================= */
/* Controller blocks (one function per Simulink block / subsystem)           */
/* ========================================================================= */

/* Inverter + DC link / LPF: H(s) = wc/(s + wc), backward Euler */
void sapf_block_lpf(SapfState *s, const SapfParams *p)
{
    float a = p->lpf_wc * p->Ts;
    s->vdc_f += (a / (1.0f + a)) * (s->Vdc - s->vdc_f);
}

/* Voltage Regulator: Sum (|-+), discrete PI (parallel, Forward Euler),
   output limits [Im_min, Im_max], clamping anti-windup (Simulink PID 1dof):
   the integrator input is zeroed while the output is saturated and the
   integrator input has the same sign as the saturation excess.            */
void sapf_block_pi(SapfState *s, const SapfParams *p)
{
    float ev = p->Vdc_ref - s->vdc_f;
    float up = p->Kp_vdc * ev + s->pi_int;
    float excess, ie;

    s->Im = clampf(up, p->Im_min, p->Im_max);
    excess = up - s->Im;
    ie = p->Ki_vdc * ev;
    if ((excess > 0.0f && ie > 0.0f) || (excess < 0.0f && ie < 0.0f)) ie = 0.0f;
    s->pi_int += p->Ts * ie;
}

/* Sinusoidal Measurement (PLL, Three-Phase) + Unity Vector [U].
   Synchronous-frame PLL, sine aligned (locks to va = V sin(wt), as the
   unit vector sin(wt), sin(wt -+ 2pi/3) needs):
     alpha/beta (amplitude invariant) -> err = sin(phi - theta)
     w = 2 pi F0 + gain_scale * (Kp_LF err + Ki_LF * integral(err))
   Outputs: U[] for the angle of this sample, pll_f, pll_mag; then the
   angle is advanced for the next sample (Forward Euler).                   */
void sapf_block_pll(SapfState *s, const SapfParams *p, float U[3])
{
    float al, be, mag, sth, cth, dpu, w;

    al  = (2.0f / 3.0f) * (s->vpcc[0] - 0.5f * s->vpcc[1] - 0.5f * s->vpcc[2]);
    be  = INV_SQRT3 * (s->vpcc[1] - s->vpcc[2]);  /* va = V sin(phi): al = V sin(phi), be = -V cos(phi) */
    mag = SAPF_SQRT(al * al + be * be);
    s->pll_mag = mag;
    sth = SAPF_SIN(s->pll_th);
    cth = SAPF_COS(s->pll_th);
    s->pll_err = (al * cth + be * sth) / ((mag > 1.0f) ? mag : 1.0f);
    dpu = p->pll_kp * s->pll_err + s->pll_int;              /* loop filter (PI) */
    s->pll_int += p->pll_ki * p->Ts * s->pll_err;
    w = TWO_PI * p->pll_f0 + p->pll_gain_scale * dpu;
    w = clampf(w, 0.5f * TWO_PI * p->pll_f0, 1.5f * TWO_PI * p->pll_f0);
    s->pll_f = w * (1.0f / TWO_PI);

    U[0] = sth;                                  /* Unity Vector [U] */
    U[1] = -0.5f * sth - SQRT3_2 * cth;          /* sin(th - 2pi/3)  */
    U[2] = -0.5f * sth + SQRT3_2 * cth;          /* sin(th + 2pi/3)  */

    s->pll_th += w * p->Ts;
    if (s->pll_th >= TWO_PI) s->pll_th -= TWO_PI;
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
    i_fb  = (int16_t)((w_idx + 1) % N);          /* D = N-1   : Delay2 output */
    i_tap = (int16_t)((w_idx + 1 + L) % N);      /* D = N-1-l : Delay1 output */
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
    s->rc_w = (int16_t)((w_idx + 1) % N);
}

/* RC Control / Sum (+ Vpcc) and PWM Generator (Three-phase, Two-level, SVM):
   m = vref/(Vdc_f/2), min-max zero sequence (= SVM), d = (1 + m + v0)/2.  */
void sapf_block_pwm(SapfState *s, const SapfParams *p)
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
    for (x = 0; x < 3; x++) {
        float d = 0.5f * (1.0f + m[x] + v0);
        if (d < 0.0f || d > 1.0f) s->n_duty_sat++;
        s->duty[x] = clampf(d, 0.0f, 1.0f);
    }
}

/* The whole "Controller" subsystem for one sample */
static void controller_step(SapfState *s, const SapfParams *p)
{
    float U[3];
    int16_t x;
    uint32_t k_en;

    sapf_block_lpf(s, p);
    sapf_block_pi(s, p);
    sapf_block_pll(s, p, U);

    /* Reference Generator: I* = Im*U, Sum4..6: I* - Iabc;
       RC Control / Step1 x error (0 before rc_enable_time) */
    k_en = (uint32_t)(p->rc_enable_time / p->Ts + 0.5f);
    s->rc_on = (s->k >= k_en) ? 1 : 0;
    for (x = 0; x < 3; x++) {
        s->istar[x] = s->Im * U[x];
        s->ierr[x]  = s->rc_on ? (s->istar[x] - s->ig[x]) : 0.0f;
    }

    sapf_block_rc(s, p);
    sapf_block_pwm(s, p);

    if (p->ctrl_delay) {                 /* real DSP: new duty from the next period */
        for (x = 0; x < 3; x++) {
            s->duty_applied[x] = s->duty_hold[x];
            s->duty_hold[x] = s->duty[x];
        }
    } else {                             /* Simulink timing: same period           */
        for (x = 0; x < 3; x++) s->duty_applied[x] = s->duty[x];
    }
}

/* ========================================================================= */
/* Metering                                                                  */
/* ========================================================================= */
static void meter_store(SapfState *s)              /* ISR part: copy samples */
{
    int16_t n = s->cyc_n, b = s->cyc_fill;

    s->cyc_buf[b][0][n] = s->ig[0];
    s->cyc_buf[b][1][n] = s->ig[1];
    s->cyc_buf[b][2][n] = s->ig[2];
    s->cyc_buf[b][3][n] = s->il[0];
    s->cyc_buf[b][4][n] = s->vpcc[0];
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
        float p = 0.0f, v2 = 0.0f, den;
        for (n = 0; n < N; n++) { p += v[n] * i[n]; v2 += v[n] * v[n]; }
        den = SAPF_SQRT(v2 * invN) * res[0][1];
        s->pf_grid = (den > 1e-3f) ? p * invN / den : 0.0f;
    }
    s->cycles++;
    s->cyc_ready = -1;
}

/* ========================================================================= */
/* One sample: measure -> control -> meter -> advance the power circuit      */
/* ========================================================================= */
void sapf_step(SapfState *s, const SapfParams *p)
{
    plant_measure(s, p);
    controller_step(s, p);
    meter_store(s);
    plant_advance(s, p);
    s->k++;
    s->t = (float)s->k * p->Ts;
}
