/*
 * main.c - PLL + repetitive-control shunt active power filter (PLL_RC.slx)
 *          on the TMS320F28379D LaunchPad, processor-in-the-loop.
 *
 * Every 100 us (ePWM1 interrupt, 10 kHz):
 *   sapf_step(): measure the simulated power circuit -> PLL, DC-link PI,
 *                reference, repetitive controller, SVM -> advance the power
 *                circuit by 100 us with the new duty cycles.
 * Background loop:
 *   sapf_meter_update(): THD / rms / power factor of the last 20 ms cycle,
 *   and the restart command.
 *
 * Nothing comes from the ADCs: the grid, line, rectifier load, filter
 * inductor, inverter and DC link are all simulated in sapf_rc.c, so the
 * board alone shows the whole system. The duty cycles are also sent to
 * ePWM1..3 (GPIO0..5) and two currents to DAC A/B, for an oscilloscope.
 *
 * In CCS (see README.md):
 *   Expressions: sapf.Vdc  sapf.Im  sapf.thd_ig[0]  sapf.thd_il  sapf.pf_grid
 *                sapf.pll_f  sapf.t  isr_us  preset  restart  sapf_p.krc ...
 *   Graphs:      log_ig_a, log_il_a, log_if_a, log_vpcc_a, log_istar_a
 *                (400 samples, 10000 Hz: the last two cycles)
 *                trend_vdc, trend_im, trend_thd (600 samples, 200 Hz: the
 *                first 3 s after a (re)start, a load step or trend_rearm)
 */
#include "F28x_Project.h"
#include "sapf_rc.h"

/* ------------------------------------------------------------------ */
/* Simulation state and parameters (watch / edit these in CCS)         */
/* ------------------------------------------------------------------ */
#pragma DATA_SECTION(sapf, "sapf_state")
SapfState  sapf;        /* everything that is computed            */
SapfParams sapf_p;      /* every parameter, editable while running */

/* commands, written from the CCS Expressions window */
volatile int16_t preset  = SAPF_PRESET_TUNED; /* 0: exact SLX values, 1: tuned       */
volatile int16_t restart = 0;   /* 1: load `preset` and restart from t = 0
                                   2: restart from t = 0 with the edited sapf_p      */
volatile int16_t pause   = 0;   /* 1: freeze the simulation                          */
volatile float   step_Rload = 0.0f; /* > 0: change the load resistance to this value
                                       now and record a new 3 s trend from this moment */
volatile int16_t trend_rearm = 0;   /* 1: record a new 3 s trend from now              */

/* ------------------------------------------------------------------ */
/* CCS graph buffers                                                   */
/* ------------------------------------------------------------------ */
#define LOG_N      400          /* two 50 Hz cycles at 10 kHz          */
#define TREND_N    600          /* 3 s at 200 Hz                       */
#define TREND_DEC  50           /* one trend point every 50 samples    */

#pragma DATA_SECTION(log_vpcc_a,  "sapf_logs")
#pragma DATA_SECTION(log_ig_a,    "sapf_logs")
#pragma DATA_SECTION(log_il_a,    "sapf_logs")
#pragma DATA_SECTION(log_if_a,    "sapf_logs")
#pragma DATA_SECTION(log_istar_a, "sapf_logs")
#pragma DATA_SECTION(trend_vdc,   "sapf_logs")
#pragma DATA_SECTION(trend_im,    "sapf_logs")
#pragma DATA_SECTION(trend_thd,   "sapf_logs")
float log_vpcc_a[LOG_N];        /* V  PCC voltage, phase a                       */
float log_ig_a[LOG_N];          /* A  grid current, phase a                      */
float log_il_a[LOG_N];          /* A  load current, phase a                      */
float log_if_a[LOG_N];          /* A  filter current, phase a (PCC -> inverter)  */
float log_istar_a[LOG_N];       /* A  reference grid current, phase a            */
float trend_vdc[TREND_N];       /* V  DC-link voltage                            */
float trend_im[TREND_N];        /* A  Im (voltage regulator output)              */
float trend_thd[TREND_N];       /* %  THD of the grid current, phase a           */
Uint16 log_i = 0, trend_n = 0, trend_div = 0;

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

    setup_gpio();
    setup_dac();
    reset_simulation(1);
    setup_epwm();

    IER |= M_INT3;                      /* ePWM1 interrupt: PIE group 3, INT1 */
    PieCtrlRegs.PIEIER3.bit.INTx1 = 1;
    EINT;
    ERTM;

    for (;;) {
        sapf_meter_update(&sapf);       /* THD etc. once per completed cycle */

        if (restart) {
            DINT;
            reset_simulation(restart == 1);
            restart = 0;
            EINT;
        }
    }
}

/* ================================================================== */
/* 10 kHz control + simulation interrupt (carrier valley of ePWM1)     */
/* ================================================================== */
__interrupt void epwm1_isr(void)
{
    Uint16 elapsed;

    if (step_Rload > 0.0f) {            /* load step requested from CCS */
        sapf_p.Rload = step_Rload;
        step_Rload = 0.0f;
        trend_rearm = 1;
    }
    if (trend_rearm) {
        trend_n = 0;
        trend_div = 0;
        trend_rearm = 0;
    }

    if (!pause) {
        sapf_step(&sapf, &sapf_p);      /* sapf.ig etc. now hold the values at t_k */

        /* waveform buffers: sample k at index k mod 400 -> two whole cycles */
        log_vpcc_a[log_i]  = sapf.vpcc[0];
        log_ig_a[log_i]    = sapf.ig[0];
        log_il_a[log_i]    = sapf.il[0];
        log_if_a[log_i]    = sapf.iff[0];
        log_istar_a[log_i] = sapf.istar[0];
        if (++log_i >= LOG_N) log_i = 0;

        /* trend buffers: first 3 s after a (re)start */
        if (trend_div == 0 && trend_n < TREND_N) {
            trend_vdc[trend_n] = sapf.Vdc;
            trend_im[trend_n]  = sapf.Im;
            trend_thd[trend_n] = sapf.thd_ig[0];
            trend_n++;
        }
        if (++trend_div >= TREND_DEC) trend_div = 0;

        /* the duty cycles on the real PWM pins (high while CTR > CMPA) */
        EPwm1Regs.CMPA.bit.CMPA = (Uint16)((float)PWM_TBPRD * (1.0f - sapf.duty_applied[0]));
        EPwm2Regs.CMPA.bit.CMPA = (Uint16)((float)PWM_TBPRD * (1.0f - sapf.duty_applied[1]));
        EPwm3Regs.CMPA.bit.CMPA = (Uint16)((float)PWM_TBPRD * (1.0f - sapf.duty_applied[2]));

        /* DAC A: grid current a, DAC B: load current a; +-30 A -> 0..4095 */
        {
            float da = 2048.0f + sapf.ig[0] * (2047.0f / 30.0f);
            float db = 2048.0f + sapf.il[0] * (2047.0f / 30.0f);
            if (da < 0.0f) da = 0.0f;
            if (da > 4095.0f) da = 4095.0f;
            if (db < 0.0f) db = 0.0f;
            if (db > 4095.0f) db = 4095.0f;
            DacaRegs.DACVALS.bit.DACVALS = (Uint16)da;
            DacbRegs.DACVALS.bit.DACVALS = (Uint16)db;
        }
    }

    /* time spent since the carrier valley (TBCLK = 10 ns) */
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
    Uint16 i;
    if (load_preset) sapf_params_preset(&sapf_p, preset);
    sapf_init(&sapf, &sapf_p);
    for (i = 0; i < LOG_N; i++) {
        log_vpcc_a[i] = log_ig_a[i] = log_il_a[i] = log_if_a[i] = log_istar_a[i] = 0.0f;
    }
    for (i = 0; i < TREND_N; i++) trend_vdc[i] = trend_im[i] = trend_thd[i] = 0.0f;
    log_i = 0;
    trend_n = 0;
    trend_div = 0;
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

    EPwm1Regs.ETSEL.bit.INTSEL = 1;     /* interrupt at CTR = 0 (carrier valley) */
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
