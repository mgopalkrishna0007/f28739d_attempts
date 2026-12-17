#!/usr/bin/env python3
"""
reference_switched.py - independent reference simulation of PLL_RC.slx.

Written from the Simulink block diagram, NOT from sapf_rc.c, to check the C code:

  * power circuit solved like SimPowerSystems does it: fixed step 5 us,
    backward-Euler companion models, every diode of the rectifier is a
    switch with Ron = 1 mOhm / Roff, the IGBT bridge is switched by a real
    triangular carrier (switching instants resolved inside each 5 us step),
    the 10 uH line inductance is a state (commutation overlap is simulated);
  * controller blocks run at the rates of the SLX: LPF, PI (sample time
    inherited = 5 us), PLL (Ts = 5 us), error at 5 us; RC at 100 us through
    the two Rate Transition blocks; PWM generator samples its reference once
    per carrier period (symmetric sampling) at the carrier valley.

The C code instead uses an averaged inverter and runs everything at 100 us.

Usage:
    python3 reference_switched.py <preset 0|1> <seconds> <out.csv> [name=value ...]
"""
import sys
import math
import numpy as np

TWO_PI = 2.0 * math.pi


def preset_params(preset):
    """Values typed from the SLX (system_root/4/8/33/43/105/130.xml)."""
    p = dict(
        Vpk=311.0, f=50.0,                       # AC Voltage Source(s)
        Rs=10e-3, Ls=10e-6,                      # Line Parameters (RL)
        Lf=2e-3, Ron=1e-3,                       # Filter (L), Universal Bridge Ron
        Cdc=3400e-6, Vdc0=750.0,                 # DC LINK Capacitor
        Rload=40.0, Rd_on=1e-3, Rd_off=1e6,      # Rectified load: R, diode Ron, off
        h=5e-6,                                  # powergui / fixed step
        Trc=1e-4,                                # Rate Transition -> RC rate
        Vref=900.0, Kp=5.0, Ki=10.0, Imin=0.0, Imax=30.0, Iint0=0.0,  # Voltage Regulator
        wc=100 * math.pi, lpf0=0.0,              # LPF (Butterworth N=1), initial output
        pll_kp=0.2, pll_ki=0.8, pll_f0=50.0, pll_th0=0.0,             # PLL block
        t_en=0.1, krc=-0.7, b0=20.1050004, b1=-20.0950004,            # Step1, Gain1, Kr(z)
        q=(0.25, 0.5, 0.25), l=2, modified=0, ff=1, delay=0,
    )
    if preset == 1:                              # "planned tuning" preset
        p.update(Vdc0=900.0, lpf0=900.0, Kp=0.1, Ki=1.0, Iint0=14.0, delay=1, t_en=0.0)
    return p


def run(p, T):
    h = p['h']
    nsub = int(round(p['Trc'] / h))             # 20 base steps per RC/PWM period
    N = int(round(1.0 / (p['pll_f0'] * p['Trc'])))
    nsteps = int(round(T / h))

    # ---------------- power circuit ----------------
    Gs = 1.0 / (p['Rs'] + p['Ls'] / h)
    Gf = 1.0 / (p['Ron'] + p['Lf'] / h)
    GR = 1.0 / p['Rload']
    gon, goff = 1.0 / p['Rd_on'], 1.0 / p['Rd_off']
    ig = [0.0, 0.0, 0.0]          # grid -> PCC
    iF = [0.0, 0.0, 0.0]          # PCC -> inverter
    Vdc = p['Vdc0']
    dstate = [0, 0, 0, 0, 0, 0]   # diodes a+,b+,c+ (to rail p), a-,b-,c- (from rail m)
    inv_cache = {}

    def build_inv(key):
        # unknowns: va vb vc vp vm vn
        A = np.zeros((6, 6))
        for x in range(3):
            gp = gon if key[x] else goff
            gm = gon if key[3 + x] else goff
            # node x: Gs(vs-vx) + Jg - Gf(vx - vn - fr Vdc) - Jf - gp(vx-vp) + gm(vm-vx) = 0
            A[x, x] += Gs + Gf + gp + gm
            A[x, 5] += -Gf
            A[x, 3] += -gp
            A[x, 4] += -gm
            # node p: sum gp(vx-vp) - GR(vp-vm) = 0
            A[3, x] += gp
            A[3, 3] += -gp
            # node m: GR(vp-vm) - sum gm(vm-vx) = 0
            A[4, x] += gm
            A[4, 4] += -gm
            # node n: sum Gf(vx - vn - fr Vdc) + Jf = 0
            A[5, x] += Gf
            A[5, 5] += -Gf
        A[3, 3] += -GR
        A[3, 4] += GR
        A[4, 3] += GR
        A[4, 4] += -GR
        return np.linalg.inv(A)

    def solve_step(vs, fr, Vdc_now):
        nonlocal dstate
        Jg = [Gs * (p['Ls'] / h) * ig[x] for x in range(3)]
        Jf = [Gf * (p['Lf'] / h) * iF[x] for x in range(3)]
        b = np.zeros(6)
        for x in range(3):
            b[x] = Gs * vs[x] + Jg[x] + Gf * fr[x] * Vdc_now - Jf[x]
            b[5] += Gf * fr[x] * Vdc_now - Jf[x]
        for _ in range(20):
            key = tuple(dstate)
            Ainv = inv_cache.get(key)
            if Ainv is None:
                Ainv = build_inv(key)
                inv_cache[key] = Ainv
            v = Ainv @ b
            va, vp, vm = v[0:3], v[3], v[4]
            new = list(dstate)
            for x in range(3):
                vfp = va[x] - vp            # forward voltage of x+
                vfm = vm - va[x]            # forward voltage of x-
                new[x] = 1 if vfp > 0.0 else 0
                new[3 + x] = 1 if vfm > 0.0 else 0
            if new == dstate:
                break
            dstate = new
        vn = v[5]
        vp_ = [v[0], v[1], v[2]]
        for x in range(3):
            ig[x] = Gs * (vs[x] - vp_[x]) + Jg[x]
            iF[x] = Gf * (vp_[x] - vn - fr[x] * Vdc_now) + Jf[x]
        il = [ig[x] - iF[x] for x in range(3)]
        return vp_, il

    # ---------------- controller states ----------------
    a_lpf = 1.0 - math.exp(-p['wc'] * h)
    vdc_f = p['lpf0']
    xI = p['Iint0']
    th = p['pll_th0'] % TWO_PI
    pint = 0.0
    q0, q1, q2 = p['q']
    l = p['l']
    D1 = N - l - 1                                # Delay1 length (197)
    # Simulink-style blocks with explicit histories
    sum1_fb = [[0.0] * l for _ in range(3)]       # Delay2 (length l) states, oldest first
    delay1 = [[0.0] * D1 for _ in range(3)]       # Delay1 states, oldest first
    fir1 = [[0.0, 0.0] for _ in range(3)]
    fir2 = [[0.0, 0.0] for _ in range(3)]
    delay199 = [[0.0] * (N - 1) for _ in range(3)]
    tf_u1 = [0.0, 0.0, 0.0]
    vrc = [0.0, 0.0, 0.0]
    duty = [0.5, 0.5, 0.5]
    duty_next = None

    # ---------------- outputs at the RC sample instants ----------------
    K = nsteps // nsub
    cols = ['t', 'vs_a', 'vpcc_a', 'vpcc_b', 'vpcc_c', 'ig_a', 'ig_b', 'ig_c', 'il_a', 'il_b', 'il_c',
            'if_a', 'if_b', 'if_c', 'Vdc', 'vdc_f', 'Im', 'pll_f', 'pll_th', 'ierr_a', 'vrc_a',
            'duty_a', 'duty_b', 'duty_c']
    out = {c: np.zeros(K) for c in cols}

    # initial PCC/load solution at t = 0 (inductor currents start at 0)
    t = 0.0
    vs = [p['Vpk'] * math.sin(TWO_PI * p['f'] * t + ph) for ph in (0.0, -TWO_PI / 3, TWO_PI / 3)]
    vpcc, il = solve_step(vs, [0.5, 0.5, 0.5], 0.0)   # one tiny settling solve, no inverter
    ig[:] = [0.0, 0.0, 0.0]; iF[:] = [0.0, 0.0, 0.0]
    vpcc = list(vs)
    il = [0.0, 0.0, 0.0]

    Im = 0.0
    kout = 0
    for n in range(nsteps):
        t = n * h
        # ---- controller at base rate (5 us) using the circuit solution at t ----
        vdc_f += a_lpf * (Vdc - vdc_f)                         # LPF (continuous, exact ZOH)
        e = p['Vref'] - vdc_f                                  # Sum |-+
        u = p['Kp'] * e + xI                                   # PI, Forward Euler
        Im = min(max(u, p['Imin']), p['Imax'])
        ex = u - Im
        ui = p['Ki'] * e
        if (ex > 0 and ui > 0) or (ex < 0 and ui < 0):        # clamping anti-windup
            ui = 0.0
        xI += h * ui
        # PLL (sine aligned SRF-PLL, per-unit loop filter)
        al = (2.0 / 3.0) * (vpcc[0] - 0.5 * vpcc[1] - 0.5 * vpcc[2])
        be = (vpcc[1] - vpcc[2]) / math.sqrt(3.0)
        mag = max(math.hypot(al, be), 1.0)
        perr = (al * math.cos(th) + be * math.sin(th)) / mag
        dpu = p['pll_kp'] * perr + pint
        pint += p['pll_ki'] * h * perr
        w = TWO_PI * p['pll_f0'] * (1.0 + dpu)
        U = [math.sin(th), math.sin(th - TWO_PI / 3), math.sin(th + TWO_PI / 3)]
        th_now, f_now = th, w / TWO_PI
        th = (th + w * h) % TWO_PI
        istar = [Im * U[x] for x in range(3)]
        gate = 1.0 if t >= p['t_en'] - 1e-12 else 0.0          # Step1
        err = [gate * (istar[x] - ig[x]) for x in range(3)]

        if n % nsub == 0:
            # ---- RC at 100 us (Rate Transition -> RC -> Rate Transition1) ----
            for x in range(3):
                d1_out = delay1[x][0]                          # Delay1 output (z^-197)
                d2_out = sum1_fb[x][0]                         # Delay2 output (z^-2)
                tf = p['b0'] * d1_out + p['b1'] * tf_u1[x]     # (b0 z + b1)/z
                tf_u1[x] = d1_out
                vrc[x] = p['krc'] * tf                         # Gain1
                xin = err[x] + d2_out                          # Sum1
                y1 = q0 * xin + q1 * fir1[x][0] + q2 * fir1[x][1]
                fir1[x] = [xin, fir1[x][0]]
                if p['modified']:
                    dd = delay199[x][0]
                    y2 = q0 * dd + q1 * fir2[x][0] + q2 * fir2[x][1]
                    fir2[x] = [dd, fir2[x][0]]
                    delay199[x] = delay199[x][1:] + [y1]
                    sig = 2.0 * y1 - y2
                else:
                    sig = y1
                # shift delays: Delay2 input is Delay1 output
                sum1_fb[x] = sum1_fb[x][1:] + [d1_out]
                delay1[x] = delay1[x][1:] + [sig]
            # ---- PWM generator: symmetric sampling at the carrier valley ----
            vref = [vrc[x] + (vpcc[x] if p['ff'] else 0.0) for x in range(3)]
            half = max(vdc_f, 1.0) / 2.0
            m = [vref[x] / half for x in range(3)]
            v0 = -(max(m) + min(m)) / 2.0                      # SVM zero sequence
            dnew = [min(max(0.5 * (1.0 + m[x] + v0), 0.0), 1.0) for x in range(3)]
            if p['delay']:
                if duty_next is None:
                    duty_next = [min(max(0.5 + vs[x] / max(Vdc, 1.0), 0.0), 1.0) for x in range(3)]
                duty, duty_next = duty_next, dnew
            else:
                duty = dnew
            # ---- log the values at t_k ----
            if kout < K:
                rec = dict(t=t, vs_a=vs[0], vpcc_a=vpcc[0], vpcc_b=vpcc[1], vpcc_c=vpcc[2],
                           ig_a=ig[0], ig_b=ig[1], ig_c=ig[2], il_a=il[0], il_b=il[1], il_c=il[2],
                           if_a=iF[0], if_b=iF[1], if_c=iF[2], Vdc=Vdc, vdc_f=vdc_f, Im=Im,
                           pll_f=f_now, pll_th=th_now, ierr_a=err[0], vrc_a=vrc[0],
                           duty_a=duty[0], duty_b=duty[1], duty_c=duty[2])
                for c in cols:
                    out[c][kout] = rec[c]
                kout += 1

        # ---- switch on-fractions over [t, t+h]: carrier valley at t_k,
        #      upper switch on for |tau - Ts/2| < d*Ts/2 (centred pulse) ----
        Tc = p['Trc']
        tau0 = (n % nsub) * h
        tau1 = tau0 + h
        fr = []
        for x in range(3):
            on0 = Tc * (1.0 - duty[x]) / 2.0
            on1 = Tc * (1.0 + duty[x]) / 2.0
            fr.append(max(0.0, min(tau1, on1) - max(tau0, on0)) / h)
        # ---- circuit: backward-Euler step to t + h ----
        t1 = t + h
        vs = [p['Vpk'] * math.sin(TWO_PI * p['f'] * t1 + ph) for ph in (0.0, -TWO_PI / 3, TWO_PI / 3)]
        Vdc_old = Vdc
        vpcc, il = solve_step(vs, fr, Vdc_old)
        Vdc = Vdc_old + h * sum(fr[x] * iF[x] for x in range(3)) / p['Cdc']
    return out


def main():
    if len(sys.argv) < 4:
        print(__doc__)
        sys.exit(1)
    preset = int(sys.argv[1])
    T = float(sys.argv[2])
    p = preset_params(preset)
    for a in sys.argv[4:]:
        k, v = a.split('=')
        if k not in p:
            raise SystemExit('unknown parameter ' + k)
        p[k] = type(p[k])(float(v)) if not isinstance(p[k], tuple) else p[k]
    out = run(p, T)
    cols = list(out.keys())
    data = np.column_stack([out[c] for c in cols])
    np.savetxt(sys.argv[3], data, delimiter=',', header=','.join(cols), comments='', fmt='%.6g')
    i = -1
    print(f"reference preset {preset}, {T} s: Vdc={out['Vdc'][i]:.1f} V Im={out['Im'][i]:.2f} A")


if __name__ == '__main__':
    main()
