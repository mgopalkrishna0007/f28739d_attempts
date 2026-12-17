/*
 * sim_main.c - runs the board code (../sapf_rc.c, unchanged) on a PC.
 *
 *   ./sapf_sim <preset 0|1> <seconds> <out.csv> [name=value ...]
 *
 * preset 0 = values of PLL_RC.slx, 1 = tuned (see sapf_params_preset()).
 * name=value overrides any SapfParams field, e.g. krc=-0.5 rc_modified=1.
 * Writes one CSV row per controller sample (10 kHz) and prints a summary.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../sapf_rc.h"

static SapfParams P;
static SapfState  S;

#define F(name) { #name, &P.name, NULL }
#define I(name) { #name, NULL, &P.name }
static struct { const char *n; float *f; int16_t *i; } fields[] = {
    F(Vs_pk), F(f_grid), F(Rs), F(Ls), F(Lf), F(Rf), F(Cdc), F(Vdc0), F(Rload), F(Lload),
    F(Ts), F(Vdc_ref), F(Kp_vdc), F(Ki_vdc), F(Im_min), F(Im_max), F(Im_init),
    F(lpf_wc), I(lpf_start_at_vdc0), F(pll_kp), F(pll_ki), F(pll_f0), F(pll_theta0),
    F(pll_gain_scale), F(rc_enable_time), F(krc), F(kr_b0), F(kr_b1), F(q0), F(q1), F(q2),
    I(rc_l), I(rc_modified), I(use_vpcc_ff), I(ctrl_delay),
};

static int set_field(const char *arg)
{
    const char *eq = strchr(arg, '=');
    size_t n, j;
    if (!eq) return 0;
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

int main(int argc, char **argv)
{
    int preset, a;
    double T;
    long K, k;
    FILE *fo;
    /* load step: "step_t=<s>" "step_R=<ohm>" (handled here, not a parameter) */
    double step_t = -1.0, step_R = 0.0;

    if (argc < 4) {
        fprintf(stderr, "usage: %s preset seconds out.csv [name=value ...]\n", argv[0]);
        return 1;
    }
    preset = atoi(argv[1]);
    T = atof(argv[2]);
    sapf_params_preset(&P, (int16_t)preset);
    for (a = 4; a < argc; a++) {
        if (strncmp(argv[a], "step_t=", 7) == 0) { step_t = atof(argv[a] + 7); continue; }
        if (strncmp(argv[a], "step_R=", 7) == 0) { step_R = atof(argv[a] + 7); continue; }
        if (!set_field(argv[a])) { fprintf(stderr, "unknown parameter: %s\n", argv[a]); return 1; }
    }
    sapf_init(&S, &P);

    fo = fopen(argv[3], "w");
    if (!fo) { perror(argv[3]); return 1; }
    fprintf(fo, "t,vs_a,vpcc_a,vpcc_b,vpcc_c,ig_a,ig_b,ig_c,il_a,il_b,il_c,if_a,if_b,if_c,"
                "Vdc,vdc_f,Im,pll_f,pll_th,pll_err,istar_a,ierr_a,ierr_b,ierr_c,vrc_a,vrc_b,vrc_c,"
                "duty_a,duty_b,duty_c,thd_ig_a,thd_ig_b,thd_ig_c,thd_il,pf,rc_on\n");

    K = (long)(T / P.Ts + 0.5);
    for (k = 0; k < K; k++) {
        if (step_t >= 0.0 && k == (long)(step_t / P.Ts + 0.5)) P.Rload = (float)step_R;
        sapf_step(&S, &P);            /* after the call, the measurements are those at t_k */
        sapf_meter_update(&S);        /* on the board this runs in the background loop */
        fprintf(fo, "%.6f,%.4f,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,"
                    "%.4f,%.4f,%.5f,%.5f,%.6f,%.6f,%.5f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,"
                    "%.6f,%.6f,%.6f,%.3f,%.3f,%.3f,%.3f,%.5f,%d\n",
                k * (double)P.Ts, S.vs[0], S.vpcc[0], S.vpcc[1], S.vpcc[2],
                S.ig[0], S.ig[1], S.ig[2], S.il[0], S.il[1], S.il[2], S.iff[0], S.iff[1], S.iff[2],
                S.Vdc, S.vdc_f, S.Im, S.pll_f, S.pll_th, S.pll_err,
                S.istar[0], S.ierr[0], S.ierr[1], S.ierr[2], S.vrc[0], S.vrc[1], S.vrc[2],
                S.duty[0], S.duty[1], S.duty[2], S.thd_ig[0], S.thd_ig[1], S.thd_ig[2],
                S.thd_il, S.pf_grid, S.rc_on);
    }
    fclose(fo);

    printf("preset %d, %.3f s: Vdc=%.1f V  Im=%.2f A  THD ig=%.2f/%.2f/%.2f %%  THD il=%.2f %%  "
           "ig_rms=%.2f A  il_rms=%.2f A  PF=%.4f  f_pll=%.4f Hz  duty_sat=%lu\n",
           preset, T, S.Vdc, S.Im, S.thd_ig[0], S.thd_ig[1], S.thd_ig[2], S.thd_il,
           S.ig_rms[0], S.il_rms, S.pf_grid, S.pll_f, (unsigned long)S.n_duty_sat);
    return 0;
}
