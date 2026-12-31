#!/usr/bin/env python3
"""
paper_figures.py - regenerates every data figure of the conference paper from
the C code (sapf_rc.c via ../sapf_sim) and the independent reference model
(../reference_switched.py). Vector PDFs, Liberation Sans 8 pt, IEEE widths.

    python3 paper_figures.py <out_dir> [data_dir]

If data_dir does not hold the runs yet, they are produced (about 3 min, the
reference model is the slow part):
    c_tuned   tuned preset, 20 s, Vdc* profile, 5 us windows 0-0.3 s, 2.9-3.0 s
    c_slx     SLX preset (values of PLL_RC.slx), 2 s
    c_step    tuned preset, Vdc* = 900 V, load step 40 -> 20 ohm at 2 s
    ref_tuned, ref_slx   independent switched reference (1 us circuit step)
    abl_*     the four configurations of Table IV (+ reference for one of them)
The numbers quoted in the paper are printed to stdout.
"""
import os
import subprocess
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, HERE)
import slstyle as sl          # noqa: E402  (loaders)
import rc_model as rcm        # noqa: E402
from compare import metrics, thd_cycles   # noqa: E402

COL1, COL2 = 3.45, 7.16        # IEEE column / page width (in)
C3 = ['#0072BD', '#D95319', '#77AC30']
GREY = '0.45'


def style():
    matplotlib.rcParams.update({
        'font.family': 'Liberation Sans', 'font.size': 8, 'axes.titlesize': 8,
        'axes.labelsize': 8, 'xtick.labelsize': 7.5, 'ytick.labelsize': 7.5,
        'legend.fontsize': 7, 'axes.linewidth': 0.6, 'lines.linewidth': 0.9,
        'axes.grid': True, 'grid.color': '0.85', 'grid.linewidth': 0.5,
        'xtick.direction': 'in', 'ytick.direction': 'in', 'xtick.major.size': 2.5,
        'ytick.major.size': 2.5, 'legend.frameon': False, 'axes.xmargin': 0,
        'pdf.fonttype': 42, 'savefig.dpi': 300, 'mathtext.fontset': 'custom',
        'mathtext.rm': 'Liberation Sans', 'mathtext.it': 'Liberation Sans:italic',
        'mathtext.bf': 'Liberation Sans:bold'})


def ensure_runs(D):
    sim = os.path.join(HERE, '..', 'sapf_sim')
    ref = os.path.join(HERE, '..', 'reference_switched.py')
    jobs = [([sim, '1', '20', D + '/c_tuned', 'fine=0:0.30', 'fine=2.90:3.00'], 'c_tuned'),
            ([sim, '0', '2.0', D + '/c_slx'], 'c_slx'),
            ([sim, '1', '4.0', D + '/c_step', 'step_t=2.0', 'step_R=20', 'vref_profile=0'], 'c_step')]
    for cmd, name in jobs:
        if not os.path.exists(D + '/' + name + '_10k.f32'):
            print(subprocess.run(cmd, check=True, capture_output=True, text=True).stdout.strip())
    procs = []
    for args, name in ((['1', '3.0'], 'ref_tuned'), (['0', '2.0'], 'ref_slx')):
        if not os.path.exists(D + '/' + name + '_10k.f32'):
            procs.append(subprocess.Popen([sys.executable, ref] + args + [D + '/' + name]))
    for p in procs:
        p.wait()


def harmonics(d, t0, t1, key):
    i0, i1 = int(round(t0 / 1e-4)), int(round(t1 / 1e-4))
    nc = (i1 - i0) // 200
    out = []
    for ph in 'abc':
        x = d[key + '_' + ph][i0:i0 + nc * 200]
        X = np.abs(np.fft.rfft(x)) / len(x) * 2
        out.append(X[np.arange(1, 51) * nc])
    return np.mean(out, axis=0)          # amplitude of h = 1..50, mean of a,b,c


def fig_frequency(D, out):
    d = sl.load(D + '/c_tuned')
    Ig, Il = harmonics(d, 1.0, 3.0, 'ig'), harmonics(d, 1.0, 3.0, 'il')
    f = np.linspace(1, 2500, 25000)
    S = rcm.responses(f)['S']
    h = np.array([5, 7, 11, 13, 17, 19, 23, 25, 29, 31, 35, 37, 41, 43, 47, 49])
    meas = Ig[h - 1] / Il[h - 1]
    Sh = np.abs(rcm.responses(h * 50.0)['S'])
    fig, ax = plt.subplots(2, 1, figsize=(COL1, 2.8), gridspec_kw=dict(hspace=0.66))
    ax[0].plot(f, 20 * np.log10(np.abs(S)), color='k', lw=0.5, label='model $|S(e^{j\\omega T_s})|$')
    ax[0].plot(h * 50, 20 * np.log10(meas), 'o', ms=3.2, mfc='none', mec=C3[1], mew=0.9,
               label='C code: $|I_{g,h}|/|I_{L,h}|$')
    ax[0].set_xlim(0, 2500); ax[0].set_ylim(-80, 5)
    ax[0].set_xlabel('Frequency (Hz)'); ax[0].set_ylabel('Magnitude (dB)')
    ax[0].legend(loc='lower right', ncol=1, handlelength=1.6)
    ax[0].set_title('(a) Sensitivity: grid-current to load-current harmonics', loc='left')
    f2 = np.linspace(1, 5000, 5000)
    for k, l in enumerate([0, 1, 2, 3, 4]):
        idx = rcm.responses(f2, l=l)['index']
        ax[1].plot(f2, idx, color='k' if l == 2 else (GREY if l in (1, 3) else '0.65'),
                   lw=1.3 if l == 2 else 0.8, ls='-' if l == 2 else (':' if l in (1, 3) else '--'),
                   label=f'$l={l}$')
    ax[1].axhline(1.0, color=C3[1], lw=0.8)
    ax[1].text(4950, 0.96, 'stability bound', color=C3[1], fontsize=7, va='top', ha='right')
    ax[1].set_xlim(0, 5000); ax[1].set_ylim(0, 1.55)
    ax[1].set_xlabel('Frequency (Hz)'); ax[1].set_ylabel('Index')
    ax[1].legend(loc='upper right', ncol=5, handlelength=1.6, columnspacing=0.8)
    ax[1].set_title('(b) Stability index $|Q(1-k_r z^{l} K_r G)|$, $k_r=-0.7$', loc='left')
    fig.savefig(out + '/fig_frequency.pdf', bbox_inches='tight', pad_inches=0.02)
    plt.close(fig)
    print('freq: h, measured dB, model dB')
    for hh, a, b in zip(h, 20 * np.log10(meas), 20 * np.log10(Sh)):
        print(f'  {hh:2d} {a:6.1f} {b:6.1f}')
    print('  max |diff| dB = %.2f' % np.max(np.abs(20 * np.log10(meas) - 20 * np.log10(Sh))))
    pred = np.sqrt(np.sum((np.abs(rcm.responses(np.arange(2, 51) * 50.0)['S']) * Il[1:]) ** 2)) / Ig[0]
    print('  grid THD measured %.2f %%, predicted from |S| %.2f %%, load THD %.2f %%' % (
        100 * np.sqrt(np.sum(Ig[1:] ** 2)) / Ig[0], 100 * pred, 100 * np.sqrt(np.sum(Il[1:] ** 2)) / Il[0]))
    for l in range(5):
        print('  max index l=%d: %.2f' % (l, rcm.responses(f2, l=l)['index'].max()))
    for s in (0.5, 2.0):
        print('  max index l=2, L x %.1f: %.2f' % (s, rcm.responses(f2, L_plant=rcm.P['L'] * s)['index'].max()))


def fig_slx(D, out):
    c, r = sl.load(D + '/c_slx'), sl.load(D + '/ref_slx')
    for key, yl, lim, fn in (('Vdc', 'DC-link voltage (V)', (0, 1300), 'fig_slx_c_vdc.pdf'),
                             ('Im', '$I_m$ (A)', (-3, 44), 'fig_slx_c_im.pdf')):
        fig, ax = plt.subplots(figsize=(COL2 / 2 - 0.08, 1.0 if key == 'Vdc' else 0.92))
        ax.plot(r['t'], r[key], color=C3[1], lw=0.8, ls='--', label='independent reference')
        ax.plot(c['t'], c[key], color='k', lw=0.7, label='C code')
        ax.set_xlim(0, 2); ax.set_ylim(*lim); ax.set_xlabel('Time (s)'); ax.set_ylabel(yl)
        ax.legend(loc='lower right' if key == 'Vdc' else 'upper center', ncol=2, handlelength=1.8)
        fig.savefig(out + '/' + fn, bbox_inches='tight', pad_inches=0.02)
        plt.close(fig)
    for name, d in (('C code', c), ('reference', r)):
        t, V, Im = d['t'], d['Vdc'], d['Im']
        e = t < 0.1
        late = t >= 0.3
        hi = Im[late] > 15
        print(f'slx {name}: Vdc min {V[e].min():.0f} at {t[e][np.argmin(V[e])]:.3f}; '
              f'max {V[t < 0.4].max():.0f} at {t[t < 0.4][np.argmax(V[t < 0.4])]:.3f}; '
              f't>0.3 s {V[late].min():.0f}..{V[late].max():.0f} mean {V[late].mean():.0f}; '
              f'Im leaves 30 A at {t[np.argmax(Im < 29.9)]:.3f}; rises again {t[late][np.argmax(hi)]:.3f}; '
              f'pulses {np.sum(np.diff(hi.astype(int)) == 1)}; '
              f'ig peak {max(np.max(np.abs(d["ig_" + p][t < 0.05])) for p in "abc"):.0f} A')


def fig_tuned(D, out):
    fine = sl.load(D + '/c_tuned', 'fine')
    d = sl.load(D + '/c_tuned')
    fig = plt.figure(figsize=(COL2, 1.7))
    gs = fig.add_gridspec(1, 3, wspace=0.42, width_ratios=[1.15, 1, 0.95])
    a0, a1, a2 = (fig.add_subplot(gs[0, k]) for k in range(3))
    w = sl.window(fine, 0.0, 0.30)
    for k, ph in enumerate('abc'):
        a0.plot(w['t'], w['ig_' + ph], color=C3[k], lw=0.45, label=f'phase {ph}')
    a0.set_xlabel('Time (s)'); a0.set_ylabel('Grid current (A)')
    a0.set_title('(a) Grid currents at start-up', loc='left')
    a0.legend(loc='upper right', ncol=3, handlelength=1.2, columnspacing=0.7)
    a0.set_ylim(-60, 75)
    w = sl.window(fine, 2.96, 3.00)
    tt = (w['t'] - 2.96) * 1e3
    a1.plot(tt, w['il_a'], color='0.6', lw=0.9, label='load $i_{La}$')
    a1.plot(tt, w['if_a'], color=C3[2], lw=0.5, label='filter $i_{fa}$')
    a1.plot(tt, w['ig_a'], color=C3[0], lw=0.5, label='grid $i_{ga}$')
    a1.plot(tt, w['vpcc_a'] / 20, color='k', lw=0.6, ls=':', label='$v_{a}/20$')
    a1.set_xlabel('Time (ms)'); a1.set_ylabel('Current (A)')
    a1.set_title('(b) Phase a in steady state', loc='left')
    a1.set_ylim(-22, 44)
    a1.legend(loc='upper center', ncol=2, handlelength=1.2, columnspacing=0.8, borderaxespad=0.2)
    Ig, Il = harmonics(d, 1.0, 3.0, 'ig'), harmonics(d, 1.0, 3.0, 'il')
    h = np.arange(2, 32)
    a2.bar(h - 0.2, 100 * Il[h - 1] / Il[0], width=0.4, color='0.6', label='load current')
    a2.bar(h + 0.2, 100 * Ig[h - 1] / Ig[0], width=0.4, color=C3[0], label='grid current')
    a2.set_yscale('log'); a2.set_ylim(0.01, 50); a2.set_xlim(1, 32)
    a2.set_xlabel('Harmonic order'); a2.set_ylabel('Amplitude (%)')
    a2.set_title('(c) Harmonic spectra', loc='left')
    a2.legend(loc='upper right', handlelength=1.0)
    fig.savefig(out + '/fig_tuned.pdf', bbox_inches='tight', pad_inches=0.02)
    plt.close(fig)


def fig_tracking(D, out):
    d = sl.load(D + '/c_tuned')
    s = sl.load(D + '/c_step')
    fig = plt.figure(figsize=(COL1, 1.95))
    gs = fig.add_gridspec(2, 1, height_ratios=[1, 0.8], hspace=0.12)
    ax = [fig.add_subplot(gs[0])]
    ax.append(fig.add_subplot(gs[1], sharex=ax[0]))
    ax[0].plot(d['t'], d['vref'], color=C3[1], lw=0.9, ls='--', label='$V_{dc}^{*}$')
    ax[0].plot(d['t'], d['Vdc'], color='k', lw=0.6, label='$V_{dc}$')
    ax[0].set_xlim(0, 20); ax[0].set_ylim(600, 1200)
    ax[0].set_ylabel('$V_{dc}$ (V)')
    ax[0].tick_params(labelbottom=False)
    ax[0].legend(loc='lower right', ncol=2)
    ax[0].text(0.01, 0.95, '(a)', transform=ax[0].transAxes, va='top')
    ax[1].plot(d['t'], d['Im'], color='k', lw=0.6)
    ax[1].set_xlim(0, 20); ax[1].set_ylim(-2, 32)
    ax[1].set_xlabel('Time (s)'); ax[1].set_ylabel('$I_m$ (A)')
    ax[1].text(0.01, 0.95, '(b)', transform=ax[1].transAxes, va='top')
    fig.savefig(out + '/fig_tracking.pdf', bbox_inches='tight', pad_inches=0.02)
    plt.close(fig)
    # numbers
    k0 = int(2.0 / 1e-4)
    th = thd_cycles(s['ig_a'][k0 - 400:k0 + 4000])
    V, Im, tt = s['Vdc'][k0:], s['Im'][k0:], s['t'][k0:] - 2.0
    ok = np.where(np.abs(V - 900) > 2)[0]
    print('step: Vdc min %.0f V at +%.3f s, back within 2 V after %.2f s; Im %.2f -> %.2f A, peak %.2f A' % (
        V.min(), tt[np.argmin(V)], tt[ok[-1]], s['Im'][k0 - 1], Im[-1], Im.max()))
    print('step: grid THD per cycle from two cycles before:', np.round(th[:14], 2))
    amps = [np.fft.rfft(s['ig_a'][k0 + c * 200:k0 + (c + 1) * 200])[5] / 100 for c in range(0, 16)]
    print('step: |ig_5| per cycle after the step:', np.round(np.abs(amps), 3))
    il5 = np.abs(np.fft.rfft(s['il_a'][k0 + 3000:k0 + 3200])[5]) / 100
    print('step: final |il_5| %.2f A, model |S5| x il5 = %.3f A' % (il5, il5 * abs(rcm.responses(np.array([250.0]))['S'][0])))


def numbers(D):
    c, r = sl.load(D + '/c_tuned'), sl.load(D + '/ref_tuned')
    for name, d in (('C code', c), ('reference', r)):
        m = metrics(d, 2.0, 3.0)
        print(f'steady 900 V {name}: ' + ', '.join(f'{k}={v:.4g}' for k, v in m.items()))
    n = min(len(c['t']), len(r['t']))
    print('max |Vdc C - Vdc ref| over 0-3 s: %.2f V' % np.max(np.abs(c['Vdc'][:n] - r['Vdc'][:n])))
    s = slice(int(2.98 / 1e-4), int(3.0 / 1e-4))
    for k in ('ig_a', 'il_a', 'if_a'):
        print(f'{k}: rms difference {np.sqrt(np.mean((c[k][s] - r[k][s]) ** 2)):.3f} A, rms {np.sqrt(np.mean(r[k][s] ** 2)):.2f} A')


def ablation(D):
    """Table IV: Simulink vs redesigned PI gains x 5 us-grid vs exact PWM instants."""
    sim = os.path.join(HERE, '..', 'sapf_sim')
    ref = os.path.join(HERE, '..', 'reference_switched.py')
    runs = [('abl_A', ['0', '3.0']), ('abl_B', ['0', '3.0', 'pwm_exact=1']),
            ('abl_C', ['1', '3.0', 'pwm_exact=0']), ('abl_D', ['1', '3.0'])]
    for name, args in runs:
        if not os.path.exists(D + '/' + name + '_10k.f32'):
            subprocess.run([sim, args[0], args[1], D + '/' + name] + args[2:], check=True, capture_output=True)
    if not os.path.exists(D + '/abl_C_ref_10k.f32'):
        subprocess.run([sys.executable, ref, '1', '3.0', D + '/abl_C_ref', 'pwm_exact=0'], check=True)
    for name in ('abl_A', 'abl_B', 'abl_C', 'abl_D', 'abl_C_ref'):
        m = metrics(sl.load(D + '/' + name), 2.0, 3.0)
        print(f'ablation {name}: THD {m["thd_ig"]:.1f} %, PF {m["pf"]:.3f}, Im {m["Im_min"]:.1f}..{m["Im_max"]:.1f} A')


def main():
    out = sys.argv[1]
    D = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.environ.get('TMPDIR', '/tmp'), 'sapf_paper')
    os.makedirs(out, exist_ok=True)
    os.makedirs(D, exist_ok=True)
    ensure_runs(D)
    style()
    fig_frequency(D, out)
    fig_slx(D, out)
    fig_tuned(D, out)
    fig_tracking(D, out)
    numbers(D)
    ablation(D)


if __name__ == '__main__':
    main()
