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

print('LPF + Voltage Regulator PI (Kp=5, Ki=10, limits 0..30, clamping)')
r = np.genfromtxt(f'{d}/blk_pi.csv', delimiter=',', names=True)
Ts, wc = 1e-4, 100 * math.pi
a = wc * Ts / (1 + wc * Ts)
yf, xi = 0.0, 0.0
Im_ref, yf_ref = [], []
for v, yf_c in zip(r['Vdc'], r['vdc_f']):
    yf += a * (v - yf)
    e = 900.0 - yf_c            # PI checked on the C filter output (float32 LPF rounding is checked above)
    u = 5.0 * e + xi
    Im = min(max(u, 0.0), 30.0)
    ui = 10.0 * e
    if (u - Im) * ui > 0:          # clamping: saturated and pushing further
        ui = 0.0
    xi += Ts * ui
    Im_ref.append(Im); yf_ref.append(yf)
report('LPF output vs backward-Euler wc/(s+wc)', np.max(np.abs(np.array(yf_ref) - r['vdc_f'])), 0.05, ' V')
report('PI output Im vs Simulink PID (Forward Euler, clamping)', np.max(np.abs(np.array(Im_ref) - r['Im'])), 1e-3, ' A')
sat_hi = np.mean(r['Im'][100:2900] == 30.0); sat_lo = np.mean(r['Im'][7000:8000] == 0.0)
report('PI saturates at 30 A while Vdc is low', 1 - sat_hi, 0.0)
report('PI saturates at 0 A while Vdc is high', 1 - sat_lo, 0.0)
# continuous LPF check: step response time constant
print('  info: LPF at 1e-4 s vs continuous filter: one-sample difference', f"{abs(a - (1 - math.exp(-wc * Ts))):.2e}")

print('PLL (sine aligned, Kp_LF=0.2, Ki_LF=0.8, per-unit loop filter)')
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

print('PWM Generator (SVM, two-level)')
r = np.genfromtxt(f'{d}/blk_pwm.csv', delimiter=',', names=True)
v = np.column_stack([r['va'], r['vb'], r['vc']])
dd = np.column_stack([r['da'], r['db'], r['dc']])
vdc = r['vdc']
vll = np.column_stack([v[:, 0] - v[:, 1], v[:, 1] - v[:, 2]])
lin = np.max(np.abs(np.column_stack([vll, v[:, 2] - v[:, 0]])), axis=1) < 0.999 * vdc
dll = np.column_stack([dd[:, 0] - dd[:, 1], dd[:, 1] - dd[:, 2]]) * vdc[:, None]
report('line-line average voltage = reference (linear range)', np.max(np.abs(dll[lin] - vll[lin])), 0.02, ' V')
report('min-max zero sequence: max(d) + min(d) = 1 (linear range)', np.max(np.abs(dd.max(1) + dd.min(1) - 1)[lin]), 1e-5)
report('duty limited to [0, 1] when over-modulated', max(0, -dd.min(), dd.max() - 1), 0.0)
print(f'  info: {np.sum(~lin)} of {len(lin)} samples were outside the linear range')

print('\nALL BLOCK TESTS PASSED' if ok else '\nSOME BLOCK TESTS FAILED')
sys.exit(0 if ok else 1)
