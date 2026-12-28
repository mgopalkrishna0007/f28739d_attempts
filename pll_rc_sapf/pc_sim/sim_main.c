/*
 * sim_main.c - runs the board code (../sapf_rc.c, unchanged) on a PC.
 *
 *   ./sapf_sim <preset 0|1> <seconds> <out_prefix> [name=value ...]
 *              [fine=t0:t1 ...] [step_t=<s> step_R=<ohm>]
 *
 * preset 0 = values of PLL_RC.slx, 1 = tuned (see sapf_params_preset()).
 * name=value overrides a SapfParams field (krc=-0.5, vref_val[2]=750, ...).
 * fine=t0:t1 logs every 5 us base step between t0 and t1 (several allowed).
 *
 * Output (float32 binary, column names in the matching .txt file):
 *   <prefix>_10k.f32    every RC step (100 us), values sampled at t_k
 *   <prefix>_fine.f32   every 5 us inside the fine windows
 *   <prefix>_trend.f32  the 4 trend buffers exactly as the board fills them
 *   <prefix>_scope.f32  the 12 scope channels of the last complete capture
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../sapf_rc.h"

static SapfParams P;
static SapfState  S;
static SapfScope  SC;
static SapfTrend  TR;
static float scope_buf[SAPF_SCOPE_CH][SAPF_SCOPE_N];
static float scope_last[SAPF_SCOPE_CH][SAPF_SCOPE_N];
static float tr_vdc[SAPF_TREND_N], tr_vref[SAPF_TREND_N], tr_im[SAPF_TREND_N], tr_thd[SAPF_TREND_N];

#define F(name) { #name, &P.name, NULL }
#define I(name) { #name, NULL, &P.name }
static struct { const char *n; float *f; int16_t *i; } fields[] = {
    F(Vs_pk), F(f_grid), F(Rs), F(Ls), F(Lf), F(Rf), F(Cdc), F(Vdc0), F(Rload), F(Lload),
    F(Ts), F(h), I(pwm_exact), I(ctrl_at_h), F(Vdc_ref), F(Kp_vdc), F(Ki_vdc), F(Im_min), F(Im_max), F(Im_init),
    I(vref_profile), I(vref_steps), F(lpf_wc), I(lpf_start_at_vdc0), F(pll_kp), F(pll_ki), F(pll_f0),
    F(pll_theta0), F(pll_gain_scale), F(rc_enable_time), F(krc), F(kr_b0), F(kr_b1), F(q0), F(q1),
    F(q2), I(rc_l), I(rc_modified), I(use_vpcc_ff), I(ctrl_delay),
};

static int set_field(const char *arg)
{
    const char *eq = strchr(arg, '=');
    size_t n, j;
    int idx;
    if (!eq) return 0;
    if (sscanf(arg, "vref_val[%d]", &idx) == 1 && idx >= 0 && idx < SAPF_PROFILE_MAX) {
        P.vref_val[idx] = (float)atof(eq + 1); return 1;
    }
    if (sscanf(arg, "vref_dur[%d]", &idx) == 1 && idx >= 0 && idx < SAPF_PROFILE_MAX) {
        P.vref_dur[idx] = (float)atof(eq + 1); return 1;
    }
    n = (size_t)(eq - arg);
    for (j = 0; j < sizeof(fields) / sizeof(fields[0]); j++) {
        if (strlen(fields[j].n) == n && strncmp(fields[j].n, arg, n) == 0) {
            if (fields[j].f) *fields[j].f = (float)atof(eq + 1);
            else *fields[j].i = (int16_t)atoi(eq + 1);
            return 1;
        }
    }
    return 0;
}

/* fine (5 us) logging through the scope hook */
#define MAXWIN 32
static double win0[MAXWIN], win1[MAXWIN];
static int nwin = 0;
static FILE *ffine;
static unsigned long nfine = 0;
static double t_isr;                 /* time of the present interrupt (double) */
static int j_sub;

static void fine_hook(const SapfState *s, void *ctx)
{
    double t = t_isr + j_sub * (double)P.h;
    int w;
    (void)ctx;
    j_sub++;
    for (w = 0; w < nwin; w++) {
        if (t >= win0[w] && t < win1[w]) {
            float r[19];
            r[0] = (float)t;
            r[1] = s->vpcc[0]; r[2] = s->vpcc[1]; r[3] = s->vpcc[2];
            r[4] = s->ig[0];   r[5] = s->ig[1];   r[6] = s->ig[2];
            r[7] = s->il[0];   r[8] = s->il[1];   r[9] = s->il[2];
            r[10] = s->iff[0]; r[11] = s->iff[1]; r[12] = s->iff[2];
            r[13] = s->Vdc;    r[14] = s->Im;     r[15] = s->vdc_f;
            r[16] = s->u[0] - s->u[1];            /* inverter line-line voltage a-b */
            r[17] = s->vs[0];  r[18] = s->pll_f;
            fwrite(r, sizeof(float), 19, ffine);
            nfine++;
            return;
        }
    }
}

static void write_names(const char *prefix, const char *suffix, const char *names)
{
    char fn[600];
    FILE *f;
    snprintf(fn, sizeof fn, "%s_%s.txt", prefix, suffix);
    f = fopen(fn, "w");
    if (f) { fputs(names, f); fputc('\n', f); fclose(f); }
}

int main(int argc, char **argv)
{
    int preset, a, c;
    double T, step_t = -1.0, step_R = 0.0;
    long K, k;
    unsigned long last_captures = 0;
    char fn[600];
    FILE *f10;
    const char *prefix;

    if (argc < 4) {
        fprintf(stderr, "usage: %s preset seconds out_prefix [name=value ...] [fine=t0:t1 ...]\n", argv[0]);
        return 1;
    }
    preset = atoi(argv[1]);
    T = atof(argv[2]);
    prefix = argv[3];
    sapf_params_preset(&P, (int16_t)preset);
    for (a = 4; a < argc; a++) {
        double t0, t1;
        if (strncmp(argv[a], "step_t=", 7) == 0) { step_t = atof(argv[a] + 7); continue; }
        if (strncmp(argv[a], "step_R=", 7) == 0) { step_R = atof(argv[a] + 7); continue; }
        if (sscanf(argv[a], "fine=%lf:%lf", &t0, &t1) == 2 && nwin < MAXWIN) {
            win0[nwin] = t0; win1[nwin] = t1; nwin++; continue;
        }
        if (!set_field(argv[a])) { fprintf(stderr, "unknown parameter: %s\n", argv[a]); return 1; }
    }
    sapf_init(&S, &P);

    for (c = 0; c < SAPF_SCOPE_CH; c++) SC.ch[c] = scope_buf[c];
    SC.dec = 4;
    SC.single = 0;
    sapf_scope_reset(&SC);
    SC.hook = fine_hook;
    TR.vdc = tr_vdc; TR.vref = tr_vref; TR.im = tr_im; TR.thd = tr_thd;
    sapf_trend_reset(&TR);

    snprintf(fn, sizeof fn, "%s_10k.f32", prefix);
    f10 = fopen(fn, "wb");
    snprintf(fn, sizeof fn, "%s_fine.f32", prefix);
    ffine = fopen(fn, "wb");
    if (!f10 || !ffine) { perror("output"); return 1; }
    write_names(prefix, "10k",
        "t vs_a vpcc_a vpcc_b vpcc_c ig_a ig_b ig_c il_a il_b il_c if_a if_b if_c Vdc vdc_f vref Im "
        "pll_f pll_err istar_a istar_b istar_c ierr_a vrc_a vrc_b vrc_c m_a m_b m_c "
        "thd_ig_a thd_ig_b thd_ig_c thd_il pf rc_on");
    write_names(prefix, "fine",
        "t vpcc_a vpcc_b vpcc_c ig_a ig_b ig_c il_a il_b il_c if_a if_b if_c Vdc Im vdc_f vinv_ab vs_a pll_f");

    K = (long)(T / P.Ts + 0.5);
    for (k = 0; k < K; k++) {
        float r[36];
        if (step_t >= 0.0 && k == (long)(step_t / P.Ts + 0.5)) P.Rload = (float)step_R;
        t_isr = k * (double)P.Ts;
        j_sub = 0;
        sapf_step(&S, &P, &SC);          /* as in the 10 kHz interrupt         */
        sapf_trend_sample(&TR, &S);
        sapf_meter_update(&S);           /* as in the background loop          */
        sapf_trend_update(&TR);
        if (SC.captures != last_captures) {          /* keep the last capture */
            last_captures = SC.captures;
            memcpy(scope_last, scope_buf, sizeof scope_last);
        }
        r[0] = (float)t_isr;
        r[1] = S.vs[0];
        r[2] = S.smp_vpcc[0]; r[3] = S.smp_vpcc[1]; r[4] = S.smp_vpcc[2];
        r[5] = S.smp_ig[0];   r[6] = S.smp_ig[1];   r[7] = S.smp_ig[2];
        r[8] = S.smp_il[0];   r[9] = S.smp_il[1];   r[10] = S.smp_il[2];
        r[11] = S.smp_iff[0]; r[12] = S.smp_iff[1]; r[13] = S.smp_iff[2];
        r[14] = S.smp_Vdc;    r[15] = S.vdc_f;      r[16] = S.vdc_ref_now; r[17] = S.Im;
        r[18] = S.pll_f;      r[19] = S.pll_err;
        r[20] = S.istar[0];   r[21] = S.istar[1];   r[22] = S.istar[2];   r[23] = S.ierr[0];
        r[24] = S.vrc[0];     r[25] = S.vrc[1];     r[26] = S.vrc[2];
        r[27] = S.m[0];       r[28] = S.m[1];       r[29] = S.m[2];
        r[30] = S.thd_ig[0];  r[31] = S.thd_ig[1];  r[32] = S.thd_ig[2];  r[33] = S.thd_il;
        r[34] = S.pf_grid;    r[35] = (float)S.rc_on;
        fwrite(r, sizeof(float), 36, f10);
    }
    fclose(f10);
    fclose(ffine);

    snprintf(fn, sizeof fn, "%s_trend.f32", prefix);
    f10 = fopen(fn, "wb");
    fwrite(tr_vdc, sizeof(float), SAPF_TREND_N, f10);
    fwrite(tr_vref, sizeof(float), SAPF_TREND_N, f10);
    fwrite(tr_im, sizeof(float), SAPF_TREND_N, f10);
    fwrite(tr_thd, sizeof(float), SAPF_TREND_N, f10);
    fclose(f10);
    snprintf(fn, sizeof fn, "%s_scope.f32", prefix);
    f10 = fopen(fn, "wb");
    fwrite(scope_last, sizeof(float), SAPF_SCOPE_CH * SAPF_SCOPE_N, f10);
    fclose(f10);

    printf("preset %d, %.3f s: Vdc=%.1f V (ref %.0f)  Im=%.2f A  THD ig=%.2f/%.2f/%.2f %%  THD il=%.2f %%  "
           "ig_rms=%.2f A  PF=%.4f  f_pll=%.4f Hz  overmod=%lu  fine rows=%lu\n",
           preset, T, S.Vdc, S.vdc_ref_now, S.Im, S.thd_ig[0], S.thd_ig[1], S.thd_ig[2], S.thd_il,
           S.ig_rms[0], S.pf_grid, S.pll_f, (unsigned long)S.n_duty_sat, nfine);
    return 0;
}
