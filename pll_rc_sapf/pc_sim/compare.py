#!/usr/bin/env python3
"""
compare.py - C code (sapf_sim) vs the independent switched reference
(reference_switched.py): plots and a metrics table.

    python3 compare.py <c_prefix> <ref_prefix> "<title>" <out_prefix> <t_end> [ripple_t0]

THD per fundamental cycle (200 samples at 10 kHz, rectangular window, exact
for 50 Hz), harmonics 2..50 as IEEE 519.
"""
import sys
import numpy as np
import matplotlib.pyplot as plt
import slstyle as sl

N = 200
HMAX = 50


def thd_cycles(x):
    nc = len(x) // N
    out = np.zeros(nc)
    for c in range(nc):
        X = np.abs(np.fft.rfft(x[c * N:(c + 1) * N])) / N * 2
        out[c] = 100 * np.sqrt(np.sum(X[2:HMAX + 1] ** 2)) / max(X[1], 1e-9)
    return out


def metrics(d, t0, t1):
    i0, i1 = int(round(t0 / 1e-4)), int(round(t1 / 1e-4))
    i0 -= i0 % N
    i1 -= i1 % N
    s = slice(i0, i1)
    th = [np.mean(thd_cycles(d['ig_' + ph][s])) for ph in 'abc']
    p_grid = np.mean(sum(d['vpcc_' + ph][s] * d['ig_' + ph][s] for ph in 'abc'))
    p_load = np.mean(sum(d['vpcc_' + ph][s] * d['il_' + ph][s] for ph in 'abc'))
    irms = np.sqrt(np.mean(d['ig_a'][s] ** 2))
    vrms = np.sqrt(np.mean(d['vpcc_a'][s] ** 2))
    return dict(thd_ig=np.mean(th), thd_il=np.mean(thd_cycles(d['il_a'][s])),
                Vdc=np.mean(d['Vdc'][s]), Vdc_pp=np.ptp(d['Vdc'][s]), Im=np.mean(d['Im'][s]),
                Im_min=np.min(d['Im'][s]), Im_max=np.max(d['Im'][s]), P_grid=p_grid, P_load=p_load,
                ig_rms=irms, pf=np.mean(d['vpcc_a'][s] * d['ig_a'][s]) / (vrms * irms))


def main():
    cpfx, rpfx, title, out, t_end = sys.argv[1:6]
    t_end = float(t_end)
    rip = float(sys.argv[6]) if len(sys.argv) > 6 else None
    sl.apply()
    c, r = sl.load(cpfx), sl.load(rpfx)
    n = min(len(c['t']), len(r['t']), int(round(t_end / 1e-4)))
    c = {k: v[:n] for k, v in c.items()}
    r = {k: v[:n] for k, v in r.items()}
    t = c['t']

    fig, ax = plt.subplots(4, 1, figsize=(11, 9.5), sharex=True)
    for a, key, lab in ((ax[0], 'Vdc', 'Vdc  [V]'), (ax[1], 'Im', 'I_m  [A]'), (ax[2], 'ig_a', 'I grid, phase a  [A] (sampled every 100 us)')):
        a.plot(r['t'], r[key], 'k', lw=1.8, label='independent switched reference (1 us)')
        a.plot(t, c[key], color='#D95319', lw=0.9, label='C code (board), 5 us')
        a.set_title(lab)
    if 'vref' in c:
        ax[0].plot(t, c['vref'], color=sl.BLUE, ls='--', lw=1.0, label='V*dc')
    ax[0].legend(loc='lower right')
    tc = (np.arange(n // N) + 1) * N * 1e-4
    ax[3].semilogy(tc, thd_cycles(r['ig_a']), 'k.-', lw=1.0, ms=3)
    ax[3].semilogy(tc, thd_cycles(c['ig_a']), '.-', color='#D95319', lw=0.8, ms=3)
    ax[3].set_title('THD of I grid, phase a  [%]  (per cycle, h <= 50)')
    ax[3].set_xlabel('Time (seconds)')
    sl.tag(fig, title + ': C code vs independent switched reference')
    fig.tight_layout(rect=(0, 0, 1, 0.98))
    sl.save(fig, out + '_overview.png', dpi=150)

    if rip is not None:
        cf, rf = sl.load(cpfx, 'fine'), sl.load(rpfx, 'fine')
        cw, rw = sl.window(cf, rip, rip + 1e-3), sl.window(rf, rip, rip + 1e-3)
        fig, ax = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
        for a, key, lab in ((ax[0], 'ig_a', 'I grid, phase a  [A]'), (ax[1], 'if_a', 'If, phase a  [A]')):
            a.plot((rw['t'] - rip) * 1e6, rw[key], 'k', lw=1.8, label='reference, every 1 us')
            a.plot((cw['t'] - rip) * 1e6, cw[key], 'o-', color='#D95319', lw=0.9, ms=2.5, label='C code, every 5 us')
            a.set_title(lab + '  -  switching ripple over 10 PWM periods')
        ax[0].legend(loc='upper right')
        ax[1].set_xlabel(f'us after t = {rip} s')
        sl.tag(fig, title + ': switching ripple, C code vs reference')
        fig.tight_layout(rect=(0, 0, 1, 0.97))
        sl.save(fig, out + '_ripple.png', dpi=150)

    t0 = max(t_end - 0.5, 0.0)
    mc, mr = metrics(c, t0, t_end), metrics(r, t0, t_end)
    rows = [('THD grid current (h<=50), mean of a,b,c [%]', 'thd_ig', '{:.2f}'),
            ('THD load current a (h<=50) [%]', 'thd_il', '{:.2f}'),
            ('Vdc mean [V]', 'Vdc', '{:.1f}'), ('Vdc peak-to-peak [V]', 'Vdc_pp', '{:.1f}'),
            ('Im mean [A]', 'Im', '{:.2f}'), ('Im min..max [A]', None, None),
            ('grid power [W]', 'P_grid', '{:.0f}'), ('load power [W]', 'P_load', '{:.0f}'),
            ('grid current rms, a [A]', 'ig_rms', '{:.2f}'), ('power factor, a', 'pf', '{:.4f}')]
    lines = [f'### {title} (averages over t = {t0:.1f} .. {t_end:.1f} s)', '',
             '| quantity | C code (board) | switched reference |', '|---|---|---|']
    for lab, key, fmt in rows:
        if key is None:
            lines.append(f"| {lab} | {mc['Im_min']:.2f} .. {mc['Im_max']:.2f} | {mr['Im_min']:.2f} .. {mr['Im_max']:.2f} |")
        else:
            lines.append(f'| {lab} | {fmt.format(mc[key])} | {fmt.format(mr[key])} |')
    s1 = slice(n - N, n)
    for col in ['ig_a', 'il_a', 'if_a']:
        e = c[col][s1] - r[col][s1]
        lines.append(f'| rms difference {col}, last cycle [A] | {np.sqrt(np.mean(e ** 2)):.3f} | '
                     f'(rms of the signal: {np.sqrt(np.mean(r[col][s1] ** 2)):.2f}) |')
    e = c['Vdc'][:n] - r['Vdc'][:n]
    lines.append(f'| max difference Vdc over the whole run [V] | {np.max(np.abs(e)):.2f} | |')
    txt = '\n'.join(lines) + '\n'
    open(out + '_metrics.md', 'w').write(txt)
    print(txt)


if __name__ == '__main__':
    main()
