#!/usr/bin/env python3
"""
reference_switched.py - independent reference simulation of PLL_RC.slx.

Written from the Simulink block diagram, NOT from sapf_rc.c, to check the C code:

  * power circuit solved like SimPowerSystems does it: fixed step 5 us,
    backward-Euler companion models, every diode of the rectifier is a
    switch with Ron = 1 mOhm / Roff, the IGBT bridge is switched by a real
    triangular carrier (switching instants resolved inside each 5 us step),
    the 10 uH line inductance is a state (commutation overlap is simulated);
  * controller: LPF, PI and PLL every 5 us (ctrl_at_h=1, the SLX rates) or
    once per carrier period (ctrl_at_h=0, the DSP rates); RC at 100 us; the
    PWM generator samples its reference once per carrier period in the middle
    of the zero vector; the gates either change only every 5 us (pwm_exact=0,
    like the SLX PWM Generator with Ts = 5e-6) or at the exact crossing
    instants (pwm_exact=1, like the ePWM);
  * the Vdc reference step profile of the C code (profile=1).

The circuit step hc (default 1 us) is independent of the 5 us base step.

Usage:
    python3 reference_switched.py <preset 0|1> <seconds> <out_prefix> [name=value ...] [fine=t0:t1 ...]
Output: <prefix>_10k.f32 (every 100 us) and <prefix>_fine.f32 (every circuit
step inside the fine windows), float32, column names in the .txt files.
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
        hc=1e-6,                                 # circuit step of this reference
        hb=5e-6,                                 # powergui / PWM Generator / PLL Ts
        Trc=1e-4,                                # Rate Transition -> RC rate
        Vref=900.0, Kp=5.0, Ki=10.0, Imin=0.0, Imax=30.0, Iint0=0.0,  # Voltage Regulator
        wc=100 * math.pi, lpf0=0.0,              # LPF (Butterworth N=1), initial output
        pll_kp=0.2, pll_ki=0.8, pll_f0=50.0, pll_th0=0.0,             # PLL block
        t_en=0.1, krc=-0.7, b0=20.1050004, b1=-20.0950004,            # Step1, Gain1, Kr(z)
        q=(0.25, 0.5, 0.25), l=2, modified=0, ff=1, delay=1,
        ctrl_at_h=1, pwm_exact=0, profile=1,
    )
    if preset == 1:                              # "planned tuning" preset
        p.update(Vdc0=900.0, lpf0=900.0, Kp=0.1, Ki=1.0, Iint0=14.0, delay=1, t_en=0.0,
                 ctrl_at_h=0, pwm_exact=1)
    return p


PROFILE = [(3.0, 900.0), (3.0, 1000.0), (2.0, 800.0), (3.0, 700.0), (3.0, 1100.0), (3.0, 900.0)]


def vref_at(p, t):
    if not p['profile']:
        return p['Vref']
    te = 0.0
    for dur, val in PROFILE:
        te += dur
        if t < te:
            return val
    return PROFILE[-1][1]


def run(p, T, windows=()):
    h = p['hc']                                   # circuit step
    nb = int(round(p['hb'] / h))                  # circuit steps per 5 us base step
    nsub = int(round(p['Trc'] / h))               # circuit steps per carrier period
    nbase = int(round(p['Trc'] / p['hb']))        # base steps per carrier period (20)
    N = int(round(1.0 / (p['pll_f0'] * p['Trc'])))
    nsteps = int(round(T / h))

    # ---------------- power circuit ----------------
    Gs = 1.0 / (p['Rs'] + p['Ls'] / h)
    Gf = 1.0 / (p['Ron'] + p['Lf'] / h)
    GR = 1.0 / p['Rload']
    gon, goff = 1.0 / p['Rd_on'], 1.0 / p['Rd_off']
    ig = [0.0, 0.0, 0.0]          # grid -> PCC
    iF = [0.0, 0.0, 0.0]          # PCC -> inverter
    st = dict(Vdc=p['Vdc0'], dstate=[0, 0, 0, 0, 0, 0])
    inv_cache = {}

    def build_inv(key):
        # unknowns: va vb vc vp vm vn
        A = np.zeros((6, 6))
        for x in range(3):
            gp = gon if key[x] else goff
            gm = gon if key[3 + x] else goff
            A[x, x] += Gs + Gf + gp + gm        # node x
            A[x, 5] += -Gf
            A[x, 3] += -gp
            A[x, 4] += -gm
            A[3, x] += gp                       # rail p
            A[3, 3] += -gp
            A[4, x] += gm                       # rail m
            A[4, 4] += -gm
            A[5, x] += Gf                       # floating inverter rail n: sum(iF) = 0
            A[5, 5] += -Gf
        A[3, 3] += -GR
        A[3, 4] += GR
        A[4, 3] += GR
        A[4, 4] += -GR
        return np.linalg.inv(A)

    def solve_step(vs, fr, Vdc_now):
        Jg = [Gs * (p['Ls'] / h) * ig[x] for x in range(3)]
        Jf = [Gf * (p['Lf'] / h) * iF[x] for x in range(3)]
        b = np.zeros(6)
        for x in range(3):
            b[x] = Gs * vs[x] + Jg[x] + Gf * fr[x] * Vdc_now - Jf[x]
            b[5] += Gf * fr[x] * Vdc_now - Jf[x]
        dstate = st['dstate']
        for _ in range(20):
            key = tuple(dstate)
            Ainv = inv_cache.get(key)
            if Ainv is None:
                Ainv = build_inv(key)
                inv_cache[key] = Ainv
            v = Ainv @ b
            new = [1 if v[x] - v[3] > 0.0 else 0 for x in range(3)] + \
                  [1 if v[4] - v[x] > 0.0 else 0 for x in range(3)]
            if new == dstate:
                break
            dstate = new
        st['dstate'] = dstate
        vn = v[5]
        vp_ = [v[0], v[1], v[2]]
        for x in range(3):
            ig[x] = Gs * (vs[x] - vp_[x]) + Jg[x]
            iF[x] = Gf * (vp_[x] - vn - fr[x] * Vdc_now) + Jf[x]
        return vp_, [ig[x] - iF[x] for x in range(3)]

    # ---------------- controller ----------------
    c = dict(vdc_f=p['lpf0'], xI=p['Iint0'], th=p['pll_th0'] % TWO_PI, pint=0.0, Im=p['Iint0'],
             f=p['pll_f0'], U=[0.0, 0.0, 0.0])
    q0, q1, q2 = p['q']
    l = p['l']
    D1 = N - l - 1
    sum1_fb = [[0.0] * l for _ in range(3)]
    delay1 = [[0.0] * D1 for _ in range(3)]
    fir1 = [[0.0, 0.0] for _ in range(3)]
    fir2 = [[0.0, 0.0] for _ in range(3)]
    delay199 = [[0.0] * (N - 1) for _ in range(3)]
    tf_u1 = [0.0, 0.0, 0.0]
    vrc = [0.0, 0.0, 0.0]

    def outer_blocks(dt, Vdc_meas, vpcc, t):
        """LPF, PI (Forward Euler, clamping), PLL (sine aligned) for one step dt"""
        c['vdc_f'] += (1.0 - math.exp(-p['wc'] * dt)) * (Vdc_meas - c['vdc_f'])
        e = vref_at(p, t) - c['vdc_f']
        u = p['Kp'] * e + c['xI']
        c['Im'] = min(max(u, p['Imin']), p['Imax'])
        ex = u - c['Im']
        ui = p['Ki'] * e
        if (ex > 0 and ui > 0) or (ex < 0 and ui < 0):
            ui = 0.0
        c['xI'] += dt * ui
        al = (2.0 / 3.0) * (vpcc[0] - 0.5 * vpcc[1] - 0.5 * vpcc[2])
        be = (vpcc[1] - vpcc[2]) / math.sqrt(3.0)
        mag = max(math.hypot(al, be), 1.0)
        th = c['th']
        perr = (al * math.cos(th) + be * math.sin(th)) / mag
        dpu = p['pll_kp'] * perr + c['pint']
        c['pint'] += p['pll_ki'] * dt * perr
        w = TWO_PI * p['pll_f0'] * (1.0 + dpu)
        c['U'] = [math.sin(th), math.sin(th - TWO_PI / 3), math.sin(th + TWO_PI / 3)]
        c['f'] = w / TWO_PI
        c['th'] = (th + w * dt) % TWO_PI

    m_use = None                   # modulation applied in the present period
    m_next = None                  # (delay = 1) modulation computed one period earlier
    gates = [0.0, 0.0, 0.0]

    K = nsteps // nsub
    cols = ['t', 'vs_a', 'vpcc_a', 'vpcc_b', 'vpcc_c', 'ig_a', 'ig_b', 'ig_c', 'il_a', 'il_b', 'il_c',
            'if_a', 'if_b', 'if_c', 'Vdc', 'vdc_f', 'vref', 'Im', 'pll_f', 'ierr_a', 'vrc_a', 'm_a', 'm_b', 'm_c']
    out = np.zeros((K, len(cols)), dtype=np.float32)
    fine_cols = ['t', 'vpcc_a', 'vpcc_b', 'vpcc_c', 'ig_a', 'ig_b', 'ig_c', 'il_a', 'il_b', 'il_c',
                 'if_a', 'if_b', 'if_c', 'Vdc']
    fine = []

    t = 0.0
    vs = [p['Vpk'] * math.sin(ph) for ph in (0.0, -TWO_PI / 3, TWO_PI / 3)]
    vpcc = list(vs)
    il = [0.0, 0.0, 0.0]
    kout = 0
    for n in range(nsteps):
        t = n * h
        jc = n % nsub                                   # circuit step inside the period
        if p['ctrl_at_h'] and n % nb == 0:              # SLX: LPF, PI, PLL every 5 us
            outer_blocks(p['hb'], st['Vdc'], vpcc, t)
        if jc == 0:
            # ---------------- sampling instant t_k (middle of the zero vector) -------
            if not p['ctrl_at_h']:                      # DSP: once per period
                outer_blocks(p['Trc'], st['Vdc'], vpcc, t)
            gate_on = 1.0 if t >= p['t_en'] - 1e-12 else 0.0
            err = [gate_on * (c['Im'] * c['U'][x] - ig[x]) for x in range(3)]
            for x in range(3):                          # RC Control
                d1_out = delay1[x][0]
                d2_out = sum1_fb[x][0]
                vrc[x] = p['krc'] * (p['b0'] * d1_out + p['b1'] * tf_u1[x])
                tf_u1[x] = d1_out
                xin = err[x] + d2_out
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
                sum1_fb[x] = sum1_fb[x][1:] + [d1_out]
                delay1[x] = delay1[x][1:] + [sig]
            # PWM generator: SVM, reference normalised by Vdc_f/2
            vr = [vrc[x] + (vpcc[x] if p['ff'] else 0.0) for x in range(3)]
            half = max(c['vdc_f'], 1.0) / 2.0
            mm = [vr[x] / half for x in range(3)]
            v0 = -(max(mm) + min(mm)) / 2.0
            mnew = [mm[x] + v0 for x in range(3)]
            if p['delay']:
                if m_next is None:
                    hv = max(p['Vdc0'], 1.0) / 2.0
                    m0 = [vs[x] / hv for x in range(3)]
                    z0 = -(max(m0) + min(m0)) / 2.0
                    m_next = [m0[x] + z0 for x in range(3)]
                m_use, m_next = m_next, mnew
            else:
                m_use = mnew
            if kout < K:
                out[kout] = [t, vs[0], vpcc[0], vpcc[1], vpcc[2], ig[0], ig[1], ig[2], il[0], il[1], il[2],
                             iF[0], iF[1], iF[2], st['Vdc'], c['vdc_f'], vref_at(p, t), c['Im'], c['f'],
                             err[0], vrc[0], m_use[0], m_use[1], m_use[2]]
                kout += 1

        # ---------------- gates for [t, t + h] ----------------
        tau0 = jc * h / p['Trc']                         # position in the period, 0..1
        if p['pwm_exact']:
            tau1 = tau0 + h / p['Trc']
            for x in range(3):
                mx = min(max(m_use[x], -1.0), 1.0)
                on0 = 0.25 * (1.0 - mx)
                on1 = 1.0 - on0
                gates[x] = max(0.0, min(tau1, on1) - max(tau0, on0)) * p['Trc'] / h
        elif n % nb == 0:                                # carrier compared every 5 us
            cr = 1.0 - 4.0 * tau0 if tau0 <= 0.5 else -3.0 + 4.0 * tau0
            for x in range(3):
                gates[x] = 1.0 if m_use[x] > cr else 0.0
        # ---------------- circuit: backward Euler to t + h ----------------
        t1 = t + h
        vs = [p['Vpk'] * math.sin(TWO_PI * p['f'] * t1 + ph) for ph in (0.0, -TWO_PI / 3, TWO_PI / 3)]
        Vdc_old = st['Vdc']
        vpcc, il = solve_step(vs, gates, Vdc_old)
        st['Vdc'] = Vdc_old + h * sum(gates[x] * iF[x] for x in range(3)) / p['Cdc']
        for (w0, w1) in windows:
            if w0 <= t1 < w1:
                fine.append([t1] + vpcc + ig + il + iF + [st['Vdc']])
                break
    return cols, out[:kout], fine_cols, np.array(fine, dtype=np.float32).reshape(-1, len(fine_cols))


def main():
    if len(sys.argv) < 4:
        print(__doc__)
        sys.exit(1)
    preset = int(sys.argv[1])
    T = float(sys.argv[2])
    p = preset_params(preset)
    windows = []
    for a in sys.argv[4:]:
        k, v = a.split('=')
        if k == 'fine':
            w0, w1 = v.split(':')
            windows.append((float(w0), float(w1)))
            continue
        if k not in p:
            raise SystemExit('unknown parameter ' + k)
        p[k] = type(p[k])(float(v))
    cols, out, fcols, fine = run(p, T, windows)
    out.astype(np.float32).tofile(sys.argv[3] + '_10k.f32')
    open(sys.argv[3] + '_10k.txt', 'w').write(' '.join(cols) + '\n')
    fine.astype(np.float32).tofile(sys.argv[3] + '_fine.f32')
    open(sys.argv[3] + '_fine.txt', 'w').write(' '.join(fcols) + '\n')
    i = cols.index
    print(f"reference preset {preset}, {T} s: Vdc={out[-1, i('Vdc')]:.1f} V Im={out[-1, i('Im')]:.2f} A")


if __name__ == '__main__':
    main()
