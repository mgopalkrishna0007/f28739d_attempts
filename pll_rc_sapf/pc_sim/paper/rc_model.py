"""
rc_model.py - discrete-time model of the implemented current loop, used for
the frequency-response analysis of the repetitive controller (RC).

Plant (inverter voltage command -> sampled grid current), regular-sampled PWM
with one carrier period of transport delay, ZOH equivalent of 1/(sL + R):
    G(z) = -z^-1 * (1 - a)/R * z^-1 / (1 - a z^-1),  a = exp(-R Ts / L)
(the minus sign: a larger inverter voltage drives less current from the grid).

RC as implemented in sapf_block_rc() (sapf_rc.c):
    C(z) = kr Kr(z) Q(z) z^(-N+l) / (1 - Q(z) z^-N)
    Q(z) = q0 z + q1 + q2 z^-1   (zero-phase form of the causal FIR q(z))
Sensitivity (grid-current harmonic / load-current harmonic):
    S(z) = (1 - Q z^-N) / (1 - Q z^-N [1 - kr z^l Kr G])
Stability (sufficient):  |Q(e^jw) [1 - kr e^jwl Kr(e^jw) G(e^jw)]| < 1.
"""
import numpy as np

P = dict(Ts=1e-4, N=200, L=2e-3 + 10e-6, R=10e-3 + 1e-3,
         kr=-0.7, b0=20.1050004, b1=-20.0950004, q=(0.25, 0.5, 0.25), l=2)


def responses(f, p=P, l=None, kr=None, L_plant=None):
    p = dict(p)
    if l is not None:
        p['l'] = l
    if kr is not None:
        p['kr'] = kr
    Lp = p['L'] if L_plant is None else L_plant
    z = np.exp(1j * 2 * np.pi * np.asarray(f) * p['Ts'])
    a = np.exp(-p['R'] * p['Ts'] / Lp)
    G = -z**-1 * (1 - a) / p['R'] * z**-1 / (1 - a / z)
    Kr = p['b0'] + p['b1'] / z
    q0, q1, q2 = p['q']
    Q = q0 * z + q1 + q2 / z
    zN = z**-p['N']
    C = p['kr'] * Kr * Q * z**(-p['N'] + p['l']) / (1 - Q * zN)
    S = (1 - Q * zN) / (1 - Q * zN * (1 - p['kr'] * z**p['l'] * Kr * G))
    idx = np.abs(Q * (1 - p['kr'] * z**p['l'] * Kr * G))
    return dict(z=z, G=G, Kr=Kr, Q=Q, C=C, S=S, index=idx)
