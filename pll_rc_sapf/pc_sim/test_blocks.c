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
        for (x = 0; x < 3; x++)                  /* input only for 2 cycles, then free response */
            S.ierr[x] = (k < 2 * S.N) ? (float)urand(&seed) : 0.0f;
        sapf_block_rc(&S, &P);
        fprintf(f, "%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n", S.ierr[0], S.ierr[1], S.ierr[2],
                S.vrc[0], S.vrc[1], S.vrc[2]);
    }
    fclose(f);
}

static void test_pi_lpf(const char *fn)
{
    FILE *f = fopen(fn, "w");
    long k;
    sapf_params_preset(&P, SAPF_PRESET_SLX);
    sapf_init(&S, &P);
    fprintf(f, "Vdc,vdc_f,Im,pi_int\n");
    for (k = 0; k < 20000; k++) {
        double t = k * 1e-4;
        /* Vdc profile: start low (Im saturates high), ramp above the reference
           (Im saturates low), then a slow sine around the reference */
        double v = (t < 0.3) ? 700.0 : (t < 0.8) ? 700.0 + 600.0 * (t - 0.3) : 900.0 + 8.0 * sin(2 * M_PI * 3.0 * t);
        S.Vdc = (float)v;
        sapf_block_lpf(&S, &P);
        sapf_block_pi(&S, &P);
        fprintf(f, "%.9g,%.9g,%.9g,%.9g\n", S.Vdc, S.vdc_f, S.Im, S.pi_int);
    }
    fclose(f);
}

static void test_pll(const char *fn)
{
    FILE *f = fopen(fn, "w");
    long k;
    double ph = 0.7;                 /* grid starts 0.7 rad ahead of the PLL */
    sapf_params_preset(&P, SAPF_PRESET_SLX);
    sapf_init(&S, &P);
    fprintf(f, "t,va,vb,vc,phi,theta,f,U_a\n");
    for (k = 0; k < 30000; k++) {
        double t = k * 1e-4, fg = (t < 1.5) ? 50.0 : 49.5;   /* frequency step at 1.5 s */
        float U[3];
        S.vpcc[0] = (float)(311.0 * sin(ph));
        S.vpcc[1] = (float)(311.0 * sin(ph - 2 * M_PI / 3));
        S.vpcc[2] = (float)(311.0 * sin(ph + 2 * M_PI / 3));
        sapf_block_pll(&S, &P, U);
        fprintf(f, "%.6f,%.6g,%.6g,%.6g,%.9g,%.9g,%.9g,%.9g\n", t, S.vpcc[0], S.vpcc[1], S.vpcc[2],
                fmod(ph, 2 * M_PI), 0.0, S.pll_f, U[0]);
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
    fprintf(f, "vdc,va,vb,vc,da,db,dc\n");
    for (k = 0; k < 5000; k++) {
        int x;
        S.vdc_f = (float)(800.0 + 100.0 * urand(&seed));
        for (x = 0; x < 3; x++) { S.vrc[x] = (float)(300.0 * urand(&seed)); S.vpcc[x] = 0.0f; }
        if (k % 10 == 0) S.vrc[0] = 900.0f;       /* some over-modulated samples */
        sapf_block_pwm(&S, &P);
        fprintf(f, "%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n", S.vdc_f, S.vref[0], S.vref[1], S.vref[2],
                S.duty[0], S.duty[1], S.duty[2]);
    }
    fclose(f);
}

int main(int argc, char **argv)
{
    const char *d = (argc > 1) ? argv[1] : ".";
    char fn[512];
    sprintf(fn, "%s/blk_rc.csv", d);      test_rc(fn, 0);
    sprintf(fn, "%s/blk_rc_mod.csv", d);  test_rc(fn, 1);
    sprintf(fn, "%s/blk_pi.csv", d);      test_pi_lpf(fn);
    sprintf(fn, "%s/blk_pll.csv", d);     test_pll(fn);
    sprintf(fn, "%s/blk_pwm.csv", d);     test_pwm(fn);
    return 0;
}
