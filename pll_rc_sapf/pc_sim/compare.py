#!/usr/bin/env python3
"""
compare.py - compares the C code (sapf_sim) with the independent switched
reference (reference_switched.py) and writes plots + a metrics table.

    python3 compare.py <c.csv> <reference.csv> <title> <out_prefix>

THD is computed per fundamental cycle (200 samples, rectangular window, exact
for 50 Hz) with harmonics 2..50, as IEEE 519 / IEC 61000-3-12 do.
"""
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

N = 200          # samples per cycle at 10 kHz
HMAX = 50


def load(fn):
    return np.genfromtxt(fn, delimiter=',', names=True)


def thd_cycles(x, hmax=HMAX):
    nc = len(x) // N
    out = np.zeros(nc)
    for c in range(nc):
        X = np.abs(np.fft.rfft(x[c * N:(c + 1) * N])) / N * 2
        out[c] = 100 * np.sqrt(np.sum(X[2:hmax + 1] ** 2)) / max(X[1], 1e-9)
    return out


def metrics(d, t0, t1):
    i0, i1 = int(round(t0 / 1e-4)), int(round(t1 / 1e-4))
    i0 -= i0 % N
    i1 -= i1 % N
    s = slice(i0, i1)
    th = [np.mean(thd_cycles(d['ig_' + ph][s])) for ph in 'abc']
    thl = np.mean(thd_cycles(d['il_a'][s]))
    p_grid = np.mean(sum(d['vpcc_' + ph][s] * d['ig_' + ph][s] for ph in 'abc'))
    p_load = np.mean(sum(d['vpcc_' + ph][s] * d['il_' + ph][s] for ph in 'abc'))
    irms = np.sqrt(np.mean(d['ig_a'][s] ** 2))
    vrms = np.sqrt(np.mean(d['vpcc_a'][s] ** 2))
    pf = np.mean(d['vpcc_a'][s] * d['ig_a'][s]) / (vrms * irms)
    return dict(thd_ig=np.mean(th), thd_ig_abc=th, thd_il=thl, Vdc_mean=np.mean(d['Vdc'][s]),
                Vdc_pp=np.ptp(d['Vdc'][s]), Im_mean=np.mean(d['Im'][s]), Im_min=np.min(d['Im'][s]),
                Im_max=np.max(d['Im'][s]), P_grid=p_grid, P_load=p_load, ig_rms=irms, pf=pf)


def main():
    cfn, rfn, title, prefix = sys.argv[1:5]
    c, r = load(cfn), load(rfn)
    n = min(len(c['t']), len(r['t']))
    t = c['t'][:n]
    T = t[-1]

    # ---------------- figure 1: whole run ----------------
    fig, ax = plt.subplots(4, 1, figsize=(11, 10), sharex=True)
    ax[0].plot(r['t'][:n], r['Vdc'][:n], 'k', lw=1.6, label='reference (switched, 1 us)')
    ax[0].plot(t, c['Vdc'][:n], 'C1', lw=1.0, label='C code (board)')
    ax[0].set_ylabel('Vdc [V]'); ax[0].legend(loc='lower right'); ax[0].grid(alpha=.3)
    ax[1].plot(r['t'][:n], r['Im'][:n], 'k', lw=1.6)
    ax[1].plot(t, c['Im'][:n], 'C1', lw=1.0)
    ax[1].set_ylabel('Im [A]'); ax[1].grid(alpha=.3)
    ax[2].plot(r['t'][:n], r['ig_a'][:n], 'k', lw=0.8)
    ax[2].plot(t, c['ig_a'][:n], 'C1', lw=0.5)
    ax[2].set_ylabel('ig_a [A]'); ax[2].grid(alpha=.3)
    tc = (np.arange(n // N) + 1) * N * 1e-4
    ax[3].semilogy(tc, thd_cycles(r['ig_a'][:n]), 'k.-', lw=1, ms=3)
    ax[3].semilogy(tc, thd_cycles(c['ig_a'][:n]), 'C1.-', lw=0.8, ms=3)
    ax[3].set_ylabel('THD ig_a [%]\n(per cycle, h<=50)'); ax[3].set_xlabel('time [s]'); ax[3].grid(alpha=.3, which='both')
    fig.suptitle(title + ': C code vs independent switched reference')
    fig.tight_layout()
    fig.savefig(prefix + '_overview.png', dpi=110)

    # ---------------- figure 2: last two cycles ----------------
    s = slice(n - 2 * N, n)
    tt = (t[s] - t[s][0]) * 1e3
    fig, ax = plt.subplots(4, 1, figsize=(11, 10), sharex=True)
    for k, (col, lab) in enumerate([('vpcc_a', 'v_pcc,a [V]'), ('il_a', 'i_load,a [A]'),
                                    ('if_a', 'i_filter,a [A] (PCC->inverter)'), ('ig_a', 'i_grid,a [A]')]):
        ax[k].plot(tt, r[col][s], 'k', lw=1.8, label='reference (switched, 1 us)')
        ax[k].plot(tt, c[col][s], 'C1', lw=1.0, label='C code (board)')
        ax[k].set_ylabel(lab); ax[k].grid(alpha=.3)
    ax[3].plot(tt, c['istar_a'][s] if 'istar_a' in c.dtype.names else c['Im'][s] * 0, 'C2--', lw=1, label='i* (C)')
    ax[0].legend(loc='upper right'); ax[3].legend(loc='upper right')
    ax[3].set_xlabel('ms (last two cycles of the run)')
    fig.suptitle(title + ': steady-state waveforms')
    fig.tight_layout()
    fig.savefig(prefix + '_steady.png', dpi=110)

    # ---------------- metrics ----------------
    t0 = max(T - 0.5, 0.0)
    mc, mr = metrics(c, t0, T), metrics(r, t0, T)
    rows = [('THD grid current (h<=50), mean a,b,c [%]', 'thd_ig', '{:.2f}'),
            ('THD load current a (h<=50) [%]', 'thd_il', '{:.2f}'),
            ('Vdc mean [V]', 'Vdc_mean', '{:.1f}'), ('Vdc peak-to-peak [V]', 'Vdc_pp', '{:.1f}'),
            ('Im mean [A]', 'Im_mean', '{:.2f}'), ('Im min..max [A]', None, None),
            ('grid power [W]', 'P_grid', '{:.0f}'), ('load power [W]', 'P_load', '{:.0f}'),
            ('grid current rms, a [A]', 'ig_rms', '{:.2f}'), ('power factor, a', 'pf', '{:.4f}')]
    lines = [f'### {title} (averages over the last {T - t0:.1f} s of a {T:.1f} s run)', '',
             '| quantity | C code (board) | switched reference |', '|---|---|---|']
    for lab, key, fmt in rows:
        if key is None:
            lines.append(f"| {lab} | {mc['Im_min']:.2f} .. {mc['Im_max']:.2f} | {mr['Im_min']:.2f} .. {mr['Im_max']:.2f} |")
        else:
            lines.append(f'| {lab} | {fmt.format(mc[key])} | {fmt.format(mr[key])} |')
    # waveform agreement over the last cycle
    s1 = slice(n - N, n)
    for col in ['ig_a', 'il_a', 'if_a']:
        e = c[col][s1] - r[col][s1]
        lines.append(f'| rms difference {col}, last cycle [A] | {np.sqrt(np.mean(e**2)):.3f} | (rms of signal {np.sqrt(np.mean(r[col][s1]**2)):.2f}) |')
    txt = '\n'.join(lines) + '\n'
    open(prefix + '_metrics.md', 'w').write(txt)
    print(txt)


if __name__ == '__main__':
    main()
