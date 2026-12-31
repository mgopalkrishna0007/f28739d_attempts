/*
 * main.c - PLL + repetitive-control shunt active power filter (PLL_RC.slx)
 *          on the TMS320F28379D LaunchPad, processor-in-the-loop.
 *
 * Every 100 us (ePWM1 interrupt at the carrier valley, 10 kHz):
 *   sapf_step(): sample the simulated power circuit (middle of the zero
 *                vector), run the controller (PLL, DC-link PI, reference,
 *                repetitive controller, SVM), then simulate the switched
 *                power circuit for the next 100 us in 20 steps of 5 us.
 * Background loop:
 *   sapf_meter_update(): THD / rms / power factor of the last 20 ms cycle
 *   sapf_trend_update(): moves new trend points into the trend buffers
 *   restart command
 *
 * Nothing comes from the ADCs: grid, line, rectifier load, coupling
 * inductor, IGBT bridge and DC link are all simulated in sapf_rc.c, so the
 * board alone shows the whole system. The duty cycles are also sent to
 * ePWM1..3 (GPIO0..5) and two currents to DAC A/B, for an oscilloscope.
 *
 * In CCS see README.md (repository root) for the full list. In short:
 *   Expressions: sapf.Vdc sapf.vdc_ref_now sapf.Im sapf.thd_ig[0] sapf.pf_grid
 *                isr_us isr_us_max preset restart pause sapf_p.Vdc_ref ...
 *   Graphs:      scope_ig_a/_b/_c, scope_if_*, scope_il_*, scope_vpcc_*
 *                (1000 points, one 50 Hz cycle, refreshed every cycle)
 *                trend_vdc, trend_vref, trend_im, trend_thd
 *                (2000 points, 10 ms apart = 20 s, then scrolling)
 */
#include "F28x_Project.h"
#include "sapf_rc.h"

/* ------------------------------------------------------------------ */
/* Simulation state and parameters (watch / edit these in CCS)         */
/* ------------------------------------------------------------------ */
#pragma DATA_SECTION(sapf, "sapf_state")
SapfState  sapf;        /* everything that is computed            */
SapfParams sapf_p;      /* every parameter, editable while running */
SapfScope  scope;       /* scope.dec, scope.single, scope.arm      */
#pragma DATA_SECTION(trend, "sapf_state")
SapfTrend  trend;       /* trend.roll                              */

/* commands, written from the CCS Expressions window */
volatile int16_t preset  = SAPF_PRESET_TUNED; /* 0: exact SLX values, 1: tuned       */
volatile int16_t restart = 0;   /* 1: load `preset` and restart from t = 0
                                   2: restart from t = 0 with the edited sapf_p      */
volatile int16_t pause   = 0;   /* 1: freeze the simulation and all graph buffers    */
volatile float   step_Rload = 0.0f; /* > 0: change the load resistance to this value */

/* ------------------------------------------------------------------ */
/* CCS graph buffers (32-bit float)                                    */
/* ------------------------------------------------------------------ */
#pragma DATA_SECTION(scope_vpcc_a, "sapf_logs")
#pragma DATA_SECTION(scope_vpcc_b, "sapf_logs")
#pragma DATA_SECTION(scope_vpcc_c, "sapf_logs")
#pragma DATA_SECTION(scope_ig_a,   "sapf_logs")
#pragma DATA_SECTION(scope_ig_b,   "sapf_logs")
#pragma DATA_SECTION(scope_ig_c,   "sapf_logs")
#pragma DATA_SECTION(scope_il_a,   "sapf_logs")
#pragma DATA_SECTION(scope_il_b,   "sapf_logs")
#pragma DATA_SECTION(scope_il_c,   "sapf_logs")
#pragma DATA_SECTION(scope_if_a,   "sapf_logs")
#pragma DATA_SECTION(scope_if_b,   "sapf_logs")
#pragma DATA_SECTION(scope_if_c,   "sapf_logs")
#pragma DATA_SECTION(trend_vdc,    "sapf_logs")
#pragma DATA_SECTION(trend_vref,   "sapf_logs")
#pragma DATA_SECTION(trend_im,     "sapf_logs")
#pragma DATA_SECTION(trend_thd,    "sapf_logs")
float scope_vpcc_a[SAPF_SCOPE_N], scope_vpcc_b[SAPF_SCOPE_N], scope_vpcc_c[SAPF_SCOPE_N]; /* V */
float scope_ig_a[SAPF_SCOPE_N],   scope_ig_b[SAPF_SCOPE_N],   scope_ig_c[SAPF_SCOPE_N];   /* A grid    */
float scope_il_a[SAPF_SCOPE_N],   scope_il_b[SAPF_SCOPE_N],   scope_il_c[SAPF_SCOPE_N];   /* A load    */
float scope_if_a[SAPF_SCOPE_N],   scope_if_b[SAPF_SCOPE_N],   scope_if_c[SAPF_SCOPE_N];   /* A filter  */
float trend_vdc[SAPF_TREND_N];  /* V  DC-link voltage                           */
float trend_vref[SAPF_TREND_N]; /* V  DC-link voltage reference                 */
float trend_im[SAPF_TREND_N];   /* A  Im (voltage-regulator output)             */
float trend_thd[SAPF_TREND_N];  /* %  THD of the grid current, phase a          */

/* CPU time of the control interrupt */
float  isr_us = 0.0f, isr_us_max = 0.0f;    /* us out of the 100 us period */
Uint32 isr_count = 0;

#define PWM_TBPRD  5000U        /* up-down, TBCLK 100 MHz -> 10 kHz             */

__interrupt void epwm1_isr(void);
static void setup_gpio(void);
static void setup_epwm(void);
static void setup_dac(void);
static void reset_simulation(int16_t load_preset);

/* ================================================================== */
void main(void)
{
    InitSysCtrl();                      /* 200 MHz (needs _LAUNCHXL_F28379D) */
    DINT;
    InitPieCtrl();
    IER = 0x0000;
    IFR = 0x0000;
    InitPieVectTable();
    EALLOW;
    PieVectTable.EPWM1_INT = &epwm1_isr;
    EDIS;

    scope.ch[0] = scope_vpcc_a; scope.ch[1]  = scope_vpcc_b; scope.ch[2]  = scope_vpcc_c;
    scope.ch[3] = scope_ig_a;   scope.ch[4]  = scope_ig_b;   scope.ch[5]  = scope_ig_c;
    scope.ch[6] = scope_il_a;   scope.ch[7]  = scope_il_b;   scope.ch[8]  = scope_il_c;
    scope.ch[9] = scope_if_a;   scope.ch[10] = scope_if_b;   scope.ch[11] = scope_if_c;
    scope.dec = 4;              /* one point every 4 x 5 us = 20 us: 1000 points = 20 ms */
    scope.single = 0;           /* new capture every grid cycle                          */
    scope.hook = 0;
    trend.vdc = trend_vdc; trend.vref = trend_vref; trend.im = trend_im; trend.thd = trend_thd;
    trend.roll = 1;             /* fill 20 s, then keep scrolling                        */

    setup_gpio();
    setup_dac();
    reset_simulation(1);
    setup_epwm();

    IER |= M_INT3;                      /* ePWM1 interrupt: PIE group 3, INT1 */
    PieCtrlRegs.PIEIER3.bit.INTx1 = 1;
    EINT;
    ERTM;

    for (;;) {
        sapf_meter_update(&sapf);       /* THD etc. once per completed cycle   */
        sapf_trend_update(&trend);      /* new trend points (and scrolling)    */

        if (restart) {
            DINT;
            reset_simulation(restart == 1);
            restart = 0;
            EINT;
        }
    }
}

/* ================================================================== */
/* 10 kHz interrupt at the valley of the ePWM1 counter                 */
/* ================================================================== */
__interrupt void epwm1_isr(void)
{
    Uint16 elapsed;

    if (step_Rload > 0.0f) {            /* load step requested from CCS */
        sapf_p.Rload = step_Rload;
        step_Rload = 0.0f;
    }

    if (!pause) {
        sapf_step(&sapf, &sapf_p, &scope);   /* controller + 20 x 5 us of circuit */
        sapf_trend_sample(&trend, &sapf);

        /* the duty cycles on the real PWM pins (high while CTR > CMPA) */
        EPwm1Regs.CMPA.bit.CMPA = (Uint16)((float)PWM_TBPRD * (1.0f - sapf.duty[0]));
        EPwm2Regs.CMPA.bit.CMPA = (Uint16)((float)PWM_TBPRD * (1.0f - sapf.duty[1]));
        EPwm3Regs.CMPA.bit.CMPA = (Uint16)((float)PWM_TBPRD * (1.0f - sapf.duty[2]));

        /* DAC A: grid current a, DAC B: load current a; +-30 A -> 0..4095 */
        {
            float da = 2048.0f + sapf.smp_ig[0] * (2047.0f / 30.0f);
            float db = 2048.0f + sapf.smp_il[0] * (2047.0f / 30.0f);
            if (da < 0.0f) da = 0.0f;
            if (da > 4095.0f) da = 4095.0f;
            if (db < 0.0f) db = 0.0f;
            if (db > 4095.0f) db = 4095.0f;
            DacaRegs.DACVALS.bit.DACVALS = (Uint16)da;
            DacbRegs.DACVALS.bit.DACVALS = (Uint16)db;
        }
    }

    /* time spent since the counter valley (TBCLK = 10 ns) */
    elapsed = EPwm1Regs.TBSTS.bit.CTRDIR ? EPwm1Regs.TBCTR
                                         : (Uint16)(2U * PWM_TBPRD - EPwm1Regs.TBCTR);
    isr_us = (float)elapsed * 0.01f;
    if (isr_us > isr_us_max) isr_us_max = isr_us;
    isr_count++;

    EPwm1Regs.ETCLR.bit.INT = 1;
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP3;
}

/* ================================================================== */
static void reset_simulation(int16_t load_preset)
{
    if (load_preset) sapf_params_preset(&sapf_p, preset);
    sapf_init(&sapf, &sapf_p);
    sapf_scope_reset(&scope);
    sapf_trend_reset(&trend);
    isr_us_max = 0.0f;
}

/* EPWM1A/B..EPWM3A/B on GPIO0..5 */
static void setup_gpio(void)
{
    EALLOW;
    GpioCtrlRegs.GPAMUX1.bit.GPIO0 = 1;
    GpioCtrlRegs.GPAMUX1.bit.GPIO1 = 1;
    GpioCtrlRegs.GPAMUX1.bit.GPIO2 = 1;
    GpioCtrlRegs.GPAMUX1.bit.GPIO3 = 1;
    GpioCtrlRegs.GPAMUX1.bit.GPIO4 = 1;
    GpioCtrlRegs.GPAMUX1.bit.GPIO5 = 1;
    EDIS;
}

/* ePWM1..3: up-down count (centre-aligned, like the SVM generator),
   10 kHz, ePWM1 is the master and interrupts at the valley (CTR = 0). */
static void setup_one_epwm(volatile struct EPWM_REGS *r, int16_t master)
{
    r->TBPRD = PWM_TBPRD;
    r->TBPHS.bit.TBPHS = 0;
    r->TBCTR = 0;
    r->TBCTL.bit.CTRMODE = 2;           /* up-down                               */
    r->TBCTL.bit.HSPCLKDIV = 0;         /* /1                                    */
    r->TBCTL.bit.CLKDIV = 0;            /* /1 -> TBCLK = EPWMCLK = 100 MHz        */
    r->TBCTL.bit.PHSEN = master ? 0 : 1;
    r->TBCTL.bit.SYNCOSEL = master ? 1 : 0;   /* master: sync out at CTR = 0      */
    r->CMPCTL.bit.SHDWAMODE = 0;        /* shadowed CMPA ...                     */
    r->CMPCTL.bit.LOADAMODE = 0;        /* ... loaded at CTR = 0                 */
    r->CMPA.bit.CMPA = PWM_TBPRD / 2;
    r->AQCTLA.bit.CAU = 2;              /* A (upper switch): set on the way up   */
    r->AQCTLA.bit.CAD = 1;              /*                   clear on the way down */
    r->AQCTLB.bit.CAU = 1;              /* B (lower switch): complement          */
    r->AQCTLB.bit.CAD = 2;
}

static void setup_epwm(void)
{
    EALLOW;
    CpuSysRegs.PCLKCR0.bit.TBCLKSYNC = 0;
    EDIS;

    setup_one_epwm(&EPwm1Regs, 1);
    setup_one_epwm(&EPwm2Regs, 0);
    setup_one_epwm(&EPwm3Regs, 0);

    EPwm1Regs.ETSEL.bit.INTSEL = 1;     /* interrupt at CTR = 0 (counter valley) */
    EPwm1Regs.ETSEL.bit.INTEN = 1;
    EPwm1Regs.ETPS.bit.INTPRD = 1;
    EPwm1Regs.ETCLR.bit.INT = 1;

    EALLOW;
    CpuSysRegs.PCLKCR0.bit.TBCLKSYNC = 1;
    EDIS;
}

static void setup_dac(void)
{
    EALLOW;
    DacaRegs.DACCTL.bit.DACREFSEL = 1;
    DacaRegs.DACCTL.bit.LOADMODE = 0;
    DacaRegs.DACOUTEN.bit.DACOUTEN = 1;
    DacaRegs.DACVALS.bit.DACVALS = 2048;
    DacbRegs.DACCTL.bit.DACREFSEL = 1;
    DacbRegs.DACCTL.bit.LOADMODE = 0;
    DacbRegs.DACOUTEN.bit.DACOUTEN = 1;
    DacbRegs.DACVALS.bit.DACVALS = 2048;
    EDIS;
    DELAY_US(10);
}
