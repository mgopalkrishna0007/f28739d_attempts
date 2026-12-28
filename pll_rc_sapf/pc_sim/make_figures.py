#!/usr/bin/env python3
"""
make_figures.py - runs the board code on the PC (sapf_sim) and saves every
figure as a PNG with a white background, in the layout of the Simulink
figures of the report (chapter 6), to ../docs/figures/.

    python3 make_figures.py            (about 15 s)

Runs:
  slx    SLX preset (exact values of PLL_RC.slx), 2 s, Vdc* = 900 V
  tuned  tuned preset, 20 s, Vdc* steps 900/1000/800/700/1100/900 V
  ki03   tuned preset with Ki_vdc = 0.3 (less overshoot), 20 s
"""
import os
import subprocess
import sys
import numpy as np
import matplotlib.pyplot as plt
import slstyle as sl

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, '..', 'docs', 'figures')
TMP = os.path.join(os.environ.get('TMPDIR', '/tmp'), 'sapf_figures')
STEPS = [(0, 3, 900), (3, 6, 1000), (6, 8, 800), (8, 11, 700), (11, 14, 1100), (14, 17, 900)]
TAG = {'slx': 'C code (same as on the board), SLX preset = values of PLL_RC.slx',
       'tuned': 'C code (same as on the board), tuned preset',
       'ki03': 'C code (same as on the board), tuned preset with Ki_vdc = 0.3'}


def run(name, preset, T, extra):
    os.makedirs(TMP, exist_ok=True)
    pfx = os.path.join(TMP, name)
    cmd = [os.path.join(HERE, 'sapf_sim'), str(preset), str(T), pfx] + extra
    print(' '.join(os.path.basename(c) if i == 0 else c for i, c in enumerate(cmd)))
    print('  ' + subprocess.run(cmd, check=True, capture_output=True, text=True).stdout.strip())
    return pfx


# ----------------------------------------------------------------------------
def fig_waveforms(fine, t0, t1, fn, tag, xlabel='Time (seconds)'):
    """Fig. 6.6 layout: V_grid / Vload / Vf left, I grid / Iload / If right"""
    w = sl.window(fine, t0, t1)
    t = w['t']
    fig, ax = plt.subplots(3, 2, figsize=(12, 6.2), sharex=True)
    sl.three(ax[0, 0], t, w, 'vpcc', 'V_grid')
    sl.three(ax[1, 0], t, w, 'vpcc', 'Vload')
    sl.three(ax[2, 0], t, w, 'vpcc', 'Vf')
    sl.three(ax[0, 1], t, w, 'ig', 'I grid')
    sl.three(ax[1, 1], t, w, 'il', 'Iload')
    sl.three(ax[2, 1], t, w, 'if', 'If')
    ax[2, 0].set_xlabel(xlabel)
    ax[2, 1].set_xlabel(xlabel)
    ax[0, 1].legend(loc='upper right', ncol=3)
    sl.tag(fig, tag)
    fig.tight_layout(rect=(0, 0, 1, 0.98))
    sl.save(fig, fn)


def fig_im_error(d, T, fn, tag):
    """Fig. 6.7 layout: Im (top), Vdc* - Vdc (bottom)"""
    w = sl.window(d, 0, T)
    fig, ax = plt.subplots(2, 1, figsize=(8, 3.6), sharex=True)
    ax[0].plot(w['t'], w['Im'], 'k', lw=1.2)
    ax[0].set_title('I_m  [A]')
    ax[1].plot(w['t'], w['vref'] - w['vdc_f'], 'k', lw=1.2)
    ax[1].set_title('V*dc - Vdc  [V]   (Vdc after the LPF = PI input, the "VdcRef - Vdc" scope)')
    ax[1].set_xlabel('Time (seconds)')
    sl.tag(fig, tag)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    sl.save(fig, fn)


def fig_vdc(d, T, fn, tag):
    """Fig. 6.8 layout: V_dc"""
    w = sl.window(d, 0, T)
    fig, ax = plt.subplots(1, 1, figsize=(8, 3.0))
    ax.plot(w['t'], w['Vdc'], 'k', lw=1.2)
    ax.set_title('V_dc  [V]')
    ax.set_ylim(0, 1300)
    ax.set_xlabel('Time (seconds)')
    sl.tag(fig, tag)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    sl.save(fig, fn)


def fig_error_currents(d, t0, t1, fn, tag):
    """the 'Error Current' scope: I* - Iabc"""
    w = sl.window(d, t0, t1)
    fig, ax = plt.subplots(1, 1, figsize=(8, 3.0))
    for i, ph in enumerate(sl.PH_NAMES):
        ax.plot(w['t'], w[f'istar_{ph}'] - w[f'ig_{ph}'], color=sl.PH[i], lw=1.1, label=f'phase {ph}')
    ax.set_title('I* - Iabc  [A]  (sampled every 100 us, as the RC sees it)')
    ax.set_xlabel('Time (seconds)')
    ax.legend(loc='upper right', ncol=3)
    sl.tag(fig, tag)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    sl.save(fig, fn)


def fig_tracking(d, fn, tag):
    w = sl.window(d, 0, 20)
    t = w['t']
    fig, ax = plt.subplots(4, 1, figsize=(11, 8.5), sharex=True)
    ax[0].plot(t, w['vref'], color=sl.BLUE, lw=1.4, ls='--', label='V*dc (reference)')
    ax[0].plot(t, w['Vdc'], 'k', lw=1.1, label='Vdc')
    ax[0].set_title('DC-link voltage  [V]')
    ax[0].legend(loc='upper left')
    ax[0].set_ylim(550, 1250)
    ax[1].plot(t, w['Im'], 'k', lw=1.1)
    ax[1].set_title('I_m (voltage-regulator output)  [A]')
    ax[2].plot(t, w['vref'] - w['Vdc'], 'k', lw=1.1)
    ax[2].set_title('V*dc - Vdc  [V]')
    th = w['thd_ig_a']
    ax[3].semilogy(t, np.maximum(th, 0.3), 'k', lw=1.1)
    ax[3].set_ylim(0.8, 200)
    ax[3].set_title('THD of the grid current, phase a  [%]  (harmonics 2..50, per cycle)')
    ax[3].set_xlabel('Time (seconds)')
    for a in ax:
        for (t0, t1, v) in STEPS[1:]:
            a.axvline(t0, color='0.55', lw=0.6, ls=':')
    sl.tag(fig, tag)
    fig.tight_layout(rect=(0, 0, 1, 0.98))
    sl.save(fig, fn)


def fig_tracking_steps(d, fn, tag):
    fig, ax = plt.subplots(1, 5, figsize=(14, 3.4))
    rows = []
    for i, (t0, t1, v) in enumerate(STEPS[1:]):
        prev = STEPS[i][2]
        w = sl.window(d, t0 - 0.2, t0 + 1.3)
        tt = w['t'] - t0
        a = ax[i]
        a.plot(tt, w['vref'], color=sl.BLUE, lw=1.4, ls='--')
        a.plot(tt, w['Vdc'], 'k', lw=1.1)
        a.set_title(f'{prev} V -> {v} V  (t = {t0} s)')
        a.set_xlabel('time after the step (s)')
        after = tt >= 0
        vv = w['Vdc'][after]
        step = v - prev
        pk = vv.max() if step > 0 else vv.min()
        outside = np.where(np.abs(vv - v) > 0.02 * abs(step))[0]
        ts = tt[after][outside[-1]] if len(outside) else 0.0
        ov = 100 * (pk - v) / step
        a.text(0.97, 0.05 if step > 0 else 0.92, f'overshoot {ov:.0f} %\nsettles (2 %) in {ts:.2f} s',
               transform=a.transAxes, ha='right', va='bottom' if step > 0 else 'top', fontsize=7,
               bbox=dict(fc='white', ec='0.7'))
        rows.append((prev, v, pk, ov, ts))
    ax[0].set_ylabel('Vdc and V*dc  [V]')
    sl.tag(fig, tag)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    sl.save(fig, fn)
    return rows


def fig_levels(fine, fn, tag):
    """grid and filter currents (with the switching ripple) at every Vdc level"""
    fig, ax = plt.subplots(5, 2, figsize=(12, 10), sharex=True)
    for i, (t0, t1, v) in enumerate(STEPS[:5]):
        w = sl.window(fine, t1 - 0.04, t1)
        tt = (w['t'] - w['t'][0]) * 1e3
        sl.three(ax[i, 0], tt, w, 'ig', f'I grid  at  Vdc* = {v} V', lw=0.9)
        sl.three(ax[i, 1], tt, w, 'if', f'If  at  Vdc* = {v} V', lw=0.9)
    ax[4, 0].set_xlabel('ms (two cycles, every 5 us point)')
    ax[4, 1].set_xlabel('ms (two cycles, every 5 us point)')
    sl.tag(fig, tag)
    fig.tight_layout(rect=(0, 0, 1, 0.98))
    sl.save(fig, fn)


def fig_ripple(fine, t0, fn, tag):
    """1 ms = 10 PWM periods: the switching ripple and the PWM pulses"""
    w = sl.window(fine, t0, t0 + 1e-3)
    tt = (w['t'] - t0) * 1e6
    fig, ax = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
    sl.three(ax[0], tt, w, 'ig', 'I grid  [A]', lw=1.1)
    sl.three(ax[1], tt, w, 'if', 'If  [A]', lw=1.1)
    ax[2].plot(tt, w['vinv_ab'], 'k', lw=0.9, drawstyle='steps-post')
    ax[2].set_title('inverter line-line voltage v_ab (average over each 5 us step)  [V]')
    ax[2].set_xlabel('us (10 PWM periods of 100 us)')
    for a in ax:
        for k in range(11):
            a.axvline(100 * k, color='0.6', lw=0.5, ls=':')
    ax[0].legend(loc='upper right', ncol=3)
    sl.tag(fig, tag)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    sl.save(fig, fn)


def fig_ccs_preview(pfx, fn, tag):
    """the CCS graph buffers exactly as the board fills them"""
    sc = np.fromfile(pfx + '_scope.f32', dtype=np.float32).reshape(12, -1)
    tr = np.fromfile(pfx + '_trend.f32', dtype=np.float32).reshape(4, -1)
    n = np.arange(sc.shape[1])
    fig, ax = plt.subplots(4, 2, figsize=(13, 9))
    names = [('scope_vpcc', 'V'), ('scope_ig', 'A'), ('scope_il', 'A'), ('scope_if', 'A')]
    for r, (nm, u) in enumerate(names):
        for i in range(3):
            ax[r, 0].plot(n, sc[3 * r + i], color=sl.PH[i], lw=1.0, label=f'{nm}_{sl.PH_NAMES[i]}')
        ax[r, 0].set_title(f'{nm}_a / _b / _c   [{u}]   (1000 samples, 20 us apart = one cycle)')
        ax[r, 0].legend(loc='upper right', ncol=3, fontsize=6)
    ax[3, 0].set_xlabel('sample')
    m = np.arange(tr.shape[1])
    ax[0, 1].plot(m, tr[1], color=sl.BLUE, ls='--', lw=1.3, label='trend_vref')
    ax[0, 1].plot(m, tr[0], 'k', lw=1.0, label='trend_vdc')
    ax[0, 1].legend(loc='upper left')
    ax[0, 1].set_title('trend_vdc, trend_vref  [V]   (2000 samples, 10 ms apart = 20 s)')
    ax[1, 1].plot(m, tr[2], 'k', lw=1.0)
    ax[1, 1].set_title('trend_im  [A]')
    ax[2, 1].semilogy(m, np.maximum(tr[3], 0.3), 'k', lw=1.0)
    ax[2, 1].set_title('trend_thd  [%]')
    ax[2, 1].set_xlabel('sample')
    ax[3, 1].axis('off')
    ax[3, 1].text(0.0, 0.95, 'CCS: View > Graph > Time, data type 32-bit floating point\n'
                  'scope_*: capacity 1000, sampling rate 50000 Hz (scope.dec = 4)\n'
                  'trend_*: capacity 2000, sampling rate 100 Hz\n'
                  'Turn on continuous refresh in the graph toolbar.',
                  va='top', fontsize=8, family='monospace')
    sl.tag(fig, tag)
    fig.tight_layout(rect=(0, 0, 1, 0.98))
    sl.save(fig, fn)


# ----------------------------------------------------------------------------
def main():
    sl.apply()
    os.makedirs(OUT, exist_ok=True)
    subprocess.run(['make', '-s', '-C', HERE, 'sapf_sim'], check=True)
    ends = [t1 for (_, t1, _) in STEPS]
    fine_tuned = ['fine=0:0.4'] + [f'fine={t - 0.04:.2f}:{t:.2f}' for t in ends] + ['fine=2.95:2.96']
    slx = run('slx', 0, 2.0, ['fine=0:0.4', 'fine=1.90:1.94', 'fine=1.95:1.96'])
    tuned = run('tuned', 1, 20.0, fine_tuned)
    ki03 = run('ki03', 1, 20.0, ['Ki_vdc=0.3'])

    for name, pfx, Tw in (('slx', slx, 2.0), ('tuned', tuned, 2.0)):
        d = sl.load(pfx, '10k')
        fine = sl.load(pfx, 'fine')
        print(f'{name}:')
        fig_waveforms(fine, 0.0, 0.375, os.path.join(OUT, f'{name}_fig6_6_waveforms_0-0.375s.png'), TAG[name])
        fig_im_error(d, Tw, os.path.join(OUT, f'{name}_fig6_7_Im_and_error.png'), TAG[name])
        fig_vdc(d, Tw, os.path.join(OUT, f'{name}_fig6_8_Vdc.png'), TAG[name])
        fig_error_currents(d, 0.0, 0.375, os.path.join(OUT, f'{name}_error_currents_0-0.375s.png'), TAG[name])

    d = sl.load(slx, '10k')
    fine = sl.load(slx, 'fine')
    fig_waveforms(fine, 1.90, 1.94, os.path.join(OUT, 'slx_waveforms_two_cycles_at_1.9s.png'), TAG['slx'])
    fig_ripple(fine, 1.95, os.path.join(OUT, 'slx_switching_ripple_1ms.png'), TAG['slx'])

    d = sl.load(tuned, '10k')
    fine = sl.load(tuned, 'fine')
    print('tuned, Vdc steps:')
    fig_tracking(d, os.path.join(OUT, 'tuned_vdc_tracking_0-20s.png'), TAG['tuned'])
    rows = fig_tracking_steps(d, os.path.join(OUT, 'tuned_vdc_tracking_steps.png'), TAG['tuned'])
    fig_waveforms(fine, 2.94, 2.98, os.path.join(OUT, 'tuned_waveforms_two_cycles_at_900V.png'), TAG['tuned'])
    fig_levels(fine, os.path.join(OUT, 'tuned_currents_at_each_Vdc_level.png'), TAG['tuned'])
    fig_ripple(fine, 2.95, os.path.join(OUT, 'tuned_switching_ripple_1ms.png'), TAG['tuned'])
    fig_ccs_preview(tuned, os.path.join(OUT, 'ccs_graph_buffers_preview.png'),
                    TAG['tuned'] + ', buffers at t = 20 s')

    d3 = sl.load(ki03, '10k')
    print('Ki_vdc = 0.3:')
    fig_tracking(d3, os.path.join(OUT, 'ki03_vdc_tracking_0-20s.png'), TAG['ki03'])
    rows3 = fig_tracking_steps(d3, os.path.join(OUT, 'ki03_vdc_tracking_steps.png'), TAG['ki03'])

    with open(os.path.join(OUT, 'vdc_tracking_steps.md'), 'w') as f:
        f.write('| step | tuned (Kp 0.1, Ki 1.0): overshoot / settling | Ki = 0.3: overshoot / settling |\n|---|---|---|\n')
        for r, r3 in zip(rows, rows3):
            f.write(f'| {r[0]} -> {r[1]} V | {r[3]:.0f} % / {r[4]:.2f} s | {r3[3]:.0f} % / {r3[4]:.2f} s |\n')
    print(open(os.path.join(OUT, 'vdc_tracking_steps.md')).read())


if __name__ == '__main__':
    sys.exit(main())
