/*
 * test_blocks.c - drives each controller block of ../sapf_rc.c with known
 * inputs and writes the outputs to CSV; test_blocks.py checks them against
 * independent (numpy, double precision) implementations of the SLX blocks.
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#include "../sapf_rc.h"

static SapfParams P;
static SapfState S;

static double urand(unsigned *seed)       /* deterministic, -1..1 */
{
    *seed = *seed * 1103515245u + 12345u;
    return ((*seed >> 8) & 0xFFFF) / 32768.0 - 1.0;
}

static void test_rc(const char *fn, int modified)
{
    FILE *f = fopen(fn, "w");
    unsigned seed = 1;
    long k;
    sapf_params_preset(&P, SAPF_PRESET_SLX);
    P.rc_modified = (int16_t)modified;
    sapf_init(&S, &P);
    fprintf(f, "e_a,e_b,e_c,v_a,v_b,v_c\n");
    for (k = 0; k < 6 * S.N; k++) {
        int x;
        for (x = 0; x < 3; x++)                  /* input for 2 cycles, then free response */
            S.ierr[x] = (k < 2 * S.N) ? (float)urand(&seed) : 0.0f;
        sapf_block_rc(&S, &P);
        fprintf(f, "%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n", S.ierr[0], S.ierr[1], S.ierr[2],
                S.vrc[0], S.vrc[1], S.vrc[2]);
    }
    fclose(f);
}

/* LPF + PI at the DSP rate (dt = Ts) and at the SLX rate (dt = h) */
static void test_pi_lpf(const char *fn, double dt)
{
    FILE *f = fopen(fn, "w");
    long k, K = (long)(2.0 / dt + 0.5);
    sapf_params_preset(&P, SAPF_PRESET_SLX);
    sapf_init(&S, &P);
    S.vdc_ref_now = 900.0f;
    fprintf(f, "Vdc,vdc_f,Im,pi_int\n");
    for (k = 0; k < K; k++) {
        double t = k * dt;
        double v = (t < 0.3) ? 700.0 : (t < 0.8) ? 700.0 + 600.0 * (t - 0.3) : 900.0 + 8.0 * sin(2 * M_PI * 3.0 * t);
        S.Vdc = (float)v;
        sapf_block_lpf(&S, &P, (float)dt);
        sapf_block_pi(&S, &P, (float)dt);
        if (k % (long)(1e-4 / dt + 0.5) == 0)
            fprintf(f, "%.9g,%.9g,%.9g,%.9g\n", S.Vdc, S.vdc_f, S.Im, S.pi_int);
    }
    fclose(f);
}

static void test_pll(const char *fn)
{
    FILE *f = fopen(fn, "w");
    long k;
    double ph = 0.7;                 /* grid starts 0.7 rad ahead of the PLL */
    sapf_params_preset(&P, SAPF_PRESET_TUNED);
    sapf_init(&S, &P);
    fprintf(f, "t,va,f,U_a\n");
    for (k = 0; k < 30000; k++) {
        double t = k * 1e-4, fg = (t < 1.5) ? 50.0 : 49.5;   /* frequency step at 1.5 s */
        S.vpcc[0] = (float)(311.0 * sin(ph));
        S.vpcc[1] = (float)(311.0 * sin(ph - 2 * M_PI / 3));
        S.vpcc[2] = (float)(311.0 * sin(ph + 2 * M_PI / 3));
        sapf_block_pll(&S, &P, P.Ts);
        fprintf(f, "%.6f,%.6g,%.9g,%.9g\n", t, S.vpcc[0], S.pll_f, S.U[0]);
        ph += 2 * M_PI * fg * 1e-4;
    }
    fclose(f);
}

static void test_pwm(const char *fn)
{
    FILE *f = fopen(fn, "w");
    unsigned seed = 7;
    long k;
    sapf_params_preset(&P, SAPF_PRESET_SLX);
    sapf_init(&S, &P);
    fprintf(f, "vdc,va,vb,vc,ma,mb,mc,fe_a,fe_b,fe_c,nq_a,nq_b,nq_c,sym_a,sym_b,sym_c\n");
    for (k = 0; k < 5000; k++) {
        int x, j;
        float m[3], fe[3] = {0, 0, 0};
        int nq[3] = {0, 0, 0}, sym[3] = {1, 1, 1};
        int g[3][SAPF_SUBMAX];
        S.vdc_f = (float)(800.0 + 100.0 * urand(&seed));
        for (x = 0; x < 3; x++) { S.vrc[x] = (float)(300.0 * urand(&seed)); S.vpcc[x] = 0.0f; }
        if (k % 10 == 0) S.vrc[0] = 900.0f;       /* some over-modulated samples */
        sapf_block_pwm_sample(&S, &P, m);
        for (x = 0; x < 3; x++) S.m[x] = m[x];
        P.pwm_exact = 1;                          /* exact switching instants */
        for (j = 0; j < S.nsub; j++) {
            sapf_block_pwm_gates(&S, &P, (int16_t)j);
            for (x = 0; x < 3; x++) fe[x] += S.gfrac[x] / (float)S.nsub;
        }
        P.pwm_exact = 0;                          /* gates every 5 us (SLX)   */
        for (j = 0; j < S.nsub; j++) {
            sapf_block_pwm_gates(&S, &P, (int16_t)j);
            for (x = 0; x < 3; x++) { nq[x] += S.gate[x]; g[x][j] = S.gate[x]; }
        }
        for (x = 0; x < 3; x++)                   /* pulse centred in the period */
            for (j = 1; j < S.nsub; j++)
                if (g[x][j] != g[x][S.nsub - j]) sym[x] = 0;
        fprintf(f, "%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%d,%d,%d,%d,%d,%d\n",
                S.vdc_f, S.vref[0], S.vref[1], S.vref[2], m[0], m[1], m[2],
                fe[0], fe[1], fe[2], nq[0], nq[1], nq[2], sym[0], sym[1], sym[2]);
    }
    fclose(f);
}

int main(int argc, char **argv)
{
    const char *d = (argc > 1) ? argv[1] : ".";
    char fn[512];
    sprintf(fn, "%s/blk_rc.csv", d);      test_rc(fn, 0);
    sprintf(fn, "%s/blk_rc_mod.csv", d);  test_rc(fn, 1);
    sprintf(fn, "%s/blk_pi_ts.csv", d);   test_pi_lpf(fn, 1e-4);
    sprintf(fn, "%s/blk_pi_h.csv", d);    test_pi_lpf(fn, 5e-6);
    sprintf(fn, "%s/blk_pll.csv", d);     test_pll(fn);
    sprintf(fn, "%s/blk_pwm.csv", d);     test_pwm(fn);
    return 0;
}
