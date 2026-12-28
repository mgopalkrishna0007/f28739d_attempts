#!/usr/bin/env python3
"""
test_blocks.py - checks every controller block of sapf_rc.c against an
independent double-precision implementation written from the SLX block
parameters (transfer functions / Simulink block equations).

    make test        (builds test_blocks, runs it, runs this script)
"""
import sys
import math
import numpy as np

d = sys.argv[1] if len(sys.argv) > 1 else '.'
ok = True


def report(name, err, tol, unit=''):
    global ok
    passed = err <= tol
    ok &= passed
    print(f"  {'PASS' if passed else 'FAIL'}  {name:58s} max error {err:.3g}{unit} (limit {tol:g}{unit})")


def lfilter(b, a, x):
    """direct-form difference equation, a[0] = 1"""
    y = np.zeros(len(x))
    for n in range(len(x)):
        acc = 0.0
        for i, bi in enumerate(b):
            if n - i >= 0 and bi != 0.0:
                acc += bi * x[n - i]
        for i in range(1, len(a)):
            if n - i >= 0 and a[i] != 0.0:
                acc -= a[i] * y[n - i]
        y[n] = acc
    return y


# --- SLX values -------------------------------------------------------------
N, l = 200, 2
krc, b0, b1 = -0.7, 20.1050004, -20.0950004
qc = np.array([0.25, 0.5, 0.25])              # Discrete FIR Filter1, causal q(z)
K = np.array([b0, b1])                         # Discrete Transfer Fcn (b0 z + b1)/z

print('RC Control (conventional): krc*Kr(z) z^-(N-l-1) q(z) / (1 - z^-(N-1) q(z))')
zd = np.zeros(N - l - 1); zd = np.concatenate([zd, qc])          # z^-(N-l-1) q(z)
num = krc * np.convolve(K, zd)
den = np.zeros(N + 2); den[0] = 1.0; den[N - 1:N + 2] -= qc       # 1 - z^-(N-1) q(z)
r = np.genfromtxt(f'{d}/blk_rc.csv', delimiter=',', names=True)
for ph in 'abc':
    y = lfilter(num, den, r['e_' + ph].astype(float))
    report(f'phase {ph}: output vs transfer function', np.max(np.abs(y - r['v_' + ph])) / np.max(np.abs(y)), 1e-5, ' (rel)')

print('RC Control (modified): ... q(z)(2 - z^-(N-1) q(z)) / (1 - z^-(N-1) q(z))^2')
zq = np.zeros(N + 2); zq[N - 1:N + 2] = qc                        # z^-(N-1) q(z)
two_minus = -zq.copy(); two_minus[0] += 2.0
num_m = krc * np.convolve(np.convolve(K, zd), two_minus)
den_m = np.convolve(den, den)
r = np.genfromtxt(f'{d}/blk_rc_mod.csv', delimiter=',', names=True)
for ph in 'abc':
    y = lfilter(num_m, den_m, r['e_' + ph].astype(float))
    report(f'phase {ph}: output vs transfer function', np.max(np.abs(y - r['v_' + ph])) / np.max(np.abs(y)), 1e-5, ' (rel)')

for fname, dt, label in (('blk_pi_ts.csv', 1e-4, 'every Ts = 100 us (DSP / tuned preset)'),
                          ('blk_pi_h.csv', 5e-6, 'every h = 5 us (SLX preset)')):
    print(f'LPF + Voltage Regulator PI (Kp=5, Ki=10, limits 0..30, clamping), {label}')
    r = np.genfromtxt(f'{d}/{fname}', delimiter=',', names=True)
    dec = int(round(1e-4 / dt))
    wc = 100 * math.pi
    a = 1.0 - math.exp(-wc * dt)                 # exact discretisation of wc/(s+wc)
    yf, xi = 0.0, 0.0
    Im_ref, yf_ref = [], []
    vdc = np.repeat(r['Vdc'], dec)               # the input was constant between rows only at dec=1;
    K = len(r['Vdc']) * dec                      # rebuild the exact input sequence instead
    tt = np.arange(K) * dt
    vin = np.where(tt < 0.3, 700.0, np.where(tt < 0.8, 700.0 + 600.0 * (tt - 0.3), 900.0 + 8.0 * np.sin(2 * math.pi * 3.0 * tt)))
    vin = vin.astype(np.float32).astype(float)
    for k, v in enumerate(vin):
        yf += a * (v - yf)
        e = 900.0 - yf
        u = 5.0 * e + xi
        Im = min(max(u, 0.0), 30.0)
        ui = 10.0 * e
        if (u - Im) * ui > 0:                    # clamping: saturated and pushing further
            ui = 0.0
        xi += dt * ui
        if k % dec == 0:
            Im_ref.append(Im); yf_ref.append(yf)
    Im_ref, yf_ref = np.array(Im_ref), np.array(yf_ref)
    report('LPF output vs exact discretisation of 100*pi/(s+100*pi)', np.max(np.abs(yf_ref - r['vdc_f'])), 0.05, ' V')
    # float32: with a = 1-exp(-wc*dt) tiny (0.0016 at 5 us), updates a*(u-y) below half an ulp
    # of y (~900 V) are rounded away, so the filter output can sit up to ~0.02 V off and the
    # PI (Kp = 5) up to ~0.1 A off. At 100 us the same limit is 0.001 V.
    tol = 0.02 if dt > 5e-5 else 0.15
    report('PI output Im vs Simulink PID (Forward Euler, clamping)', np.max(np.abs(Im_ref - r['Im'])), tol, ' A')
    sat_hi = np.mean(r['Im'][100:2900] == 30.0); sat_lo = np.mean(r['Im'][7000:8000] == 0.0)
    report('PI saturates at 30 A while Vdc is low', 1 - sat_hi, 0.0)
    report('PI saturates at 0 A while Vdc is high', 1 - sat_lo, 0.0)

print('PLL (sine aligned, Kp_LF=0.2, Ki_LF=0.8, per-unit loop filter, every 100 us)')
r = np.genfromtxt(f'{d}/blk_pll.csv', delimiter=',', names=True)
va = r['va'] / 311.0
ua = r['U_a']
t = r['t']
ss = (t > 1.2) & (t < 1.5)
report('locked at 50 Hz: |U_a - v_a/311| (t = 1.2..1.5 s)', np.max(np.abs(ua[ss] - va[ss])), 0.02)
report('frequency estimate at 50 Hz', np.max(np.abs(r['f'][ss] - 50.0)), 0.01, ' Hz')
ss2 = (t > 2.8)
report('frequency estimate after a step to 49.5 Hz', np.max(np.abs(r['f'][ss2] - 49.5)), 0.02, ' Hz')
report('locked at 49.5 Hz: |U_a - v_a/311| (t > 2.8 s)', np.max(np.abs(ua[ss2] - va[ss2])), 0.02)
above = np.where((np.abs(ua - va) > 0.05) & (t < 1.5))[0]
t_lock = t[above[-1] + 1] if len(above) else 0.0
print(f'  info: |U_a - v_a/311| stays below 0.05 from t = {t_lock:.3f} s (initial phase error 0.7 rad)')

print('PWM Generator (SVM, two-level, symmetric)')
r = np.genfromtxt(f'{d}/blk_pwm.csv', delimiter=',', names=True)
v = np.column_stack([r['va'], r['vb'], r['vc']])
m = np.column_stack([r['ma'], r['mb'], r['mc']])
dd = np.clip(0.5 * (1 + m), 0, 1)
vdc = r['vdc']
vll = np.column_stack([v[:, 0] - v[:, 1], v[:, 1] - v[:, 2]])
lin = np.max(np.abs(np.column_stack([vll, v[:, 2] - v[:, 0]])), axis=1) < 0.999 * vdc
dll = np.column_stack([dd[:, 0] - dd[:, 1], dd[:, 1] - dd[:, 2]]) * vdc[:, None]
report('line-line average voltage = reference (linear range)', np.max(np.abs(dll[lin] - vll[lin])), 0.02, ' V')
report('min-max zero sequence: max(m) + min(m) = 0 (linear range)', np.max(np.abs(m.max(1) + m.min(1))[lin]), 1e-5)
fe = np.column_stack([r['fe_a'], r['fe_b'], r['fe_c']])
report('exact gates: on-time / period = duty', np.max(np.abs(fe - dd)), 1e-5)
nq = np.column_stack([r['nq_a'], r['nq_b'], r['nq_c']]) / 20.0
report('5 us gates (SLX): on-time within one 10 % step of the duty', np.max(np.abs(nq - dd)), 0.1 + 1e-6)
sym = np.column_stack([r['sym_a'], r['sym_b'], r['sym_c']])
report('5 us gates (SLX): pulse centred in the carrier period', 1 - np.min(sym), 0.0)
print(f'  info: {np.sum(~lin)} of {len(lin)} samples were outside the linear range')

print('\nALL BLOCK TESTS PASSED' if ok else '\nSOME BLOCK TESTS FAILED')
sys.exit(0 if ok else 1)
