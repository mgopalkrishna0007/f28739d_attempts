%% PLL_RC_standalone_v2.m
% Standalone 3P3W SAPF + Pandove-type modified repetitive controller (RC).
% Replacement for PLL_RC_standalone.m with bug fixes, cleaner logging/plots
% and a Pandove-style before/after report.   Tested logic: Octave 8 / MATLAB R2023b syntax.
%
% FIXES vs the previous script
%  1. Clarke transform: Tcl was missing the 2/3 factor, so Tinv*Tcl = 1.5 instead of 1.
%     All abc currents/voltages read back were 1.5x too big and the diode-load coupling
%     was wrong by 2.25x (load current peak ~118 A instead of ~57 A).
%  2. KCL drift: i_load = s*i_d jumps at every diode commutation but i_g, i_f were
%     integrated states, so i_g + i_f - i_load drifted for ever. i_g is now slaved to
%     i_g = i_load - i_f every step (instant commutation, Ls overlap << 10 us).
%  3. PLL detector had the wrong sign/phase (locked 90 deg away) and was un-normalised.
%  4. RC delay bookkeeping: delays are now derived from N and l (Pandove: z^-(N-l) tap,
%     l-sample feedback) instead of hard-coded 199/197/2, and a 1-sample controller
%     computation delay is modelled (the Simulink model has it, the old script did not).
%  5. RC memory: loose runaway guard + saturation counters (a tight clamp breaks the RC).
%  6. Start-up: grid-voltage feed-forward (switchable) so the RC does not start from V=0
%     against a stiff 311 V grid (this is what produced ~500 A at enable).
%  7. PWM: exact on-time inside every 10 us step (no 20 % duty quantisation).
%  8. Outer PI: bump-less start, output limit + anti-windup, 100-sample moving average
%     on Vdc (nulls 100 Hz multiples incl. the 300 Hz ripple).
%  9. THD: integer-cycle rectangular-window DFT at the controller sample rate.
% 10. Logging at 100 us (not 10 us) -> ~10x less memory; PWM detail logged only for a
%     short zoom window.

clear; clc; close all;

%% ============================ 1) USER SETTINGS ============================
Tstop         = 3.0;      % s   (1..5 s: enough for Vdc loop + RC convergence)
apfEnableTime = 0.5;      % s   SAPF + RC switched on (before: load only = baseline)
dt            = 1e-5;     % s   electrical / PWM step
TsC           = 1e-4;     % s   controller + RC step (fs = 10 kHz)
fsw           = 10e3;     % Hz  carrier

useOuterPI    = true;     % true: Pandove outer Vdc PI sets I_m;  false: fixed I_m
I_m_manual    = 57;       % A peak (used if useOuterPI=false, and as PI start value)
Vdc_ref       = 850;      % V
ImMin = 0;  ImMax = 100;  % A   limits of the outer PI

useIdealPLL   = true;     % true: theta = w0*t ; false: SRF-PLL below
useGridFF     = true;     % true: add measured PCC voltage to the RC voltage (recommended)
computeDelay  = 1;        % controller samples between measurement and PWM update (0 or 1)

% --- RC (Pandove): N samples/cycle, l = delay of K(z)*G(z) in samples -------------
lRC           = 2;        % must equal the real delay of K*G (plant 1 + computeDelay 1 = 2)
rcLeak        = 1.0;      % 1.0 = pure Pandove. 0.98-0.99 adds a forgetting factor (Sun 2014)
xClamp        = 2000;     % A  runaway guard on the RC memory (must NOT engage in normal runs;
                          %    a tight clamp, e.g. 150 A, breaks the periodic memory and the RC fails)
VrcMax        = 350;      % V  RC output saturation (as in the SLX)
Kr_num        = [-20.1050004, 20.0950004];   % K(z) = Kr_num(1) + Kr_num(2) z^-1  (as in the SLX)

% --- optional events (set Inf to disable) -------------------------------------
loadStepTime  = Inf;      % s   load R divided by loadStepFactor at this time
loadStepFactor= 1.5;

doPlots       = true;
zoomWin       = [Tstop-0.04, Tstop];   % full-rate PWM/inverter detail window

%% ============================ 2) PARAMETERS ===============================
f0 = 50;  w0 = 2*pi*f0;  Vs_pk = 311;
phase = [0, -2*pi/3, 2*pi/3];
Rs = 10e-3;  Ls = 10e-6;                 % source impedance
Lf = 2e-3;   Rf = 0;                     % SAPF coupling inductor
Cdc = 3400e-6;  Vdc0 = 700;              % DC link
Rload = 10;  Lload = 14e-3;              % diode-bridge DC side
Kp_vdc = 0.1; Ki_vdc = 1.0;              % outer PI (from SLX)
Kp_pll = 180; Ki_pll = 3200;             % per-unit SRF-PLL gains (Simscape default)
qcoef  = [0.25 0.5 0.25];                % q(z)

N   = round(1/(f0*TsC));                 % 200
assert(abs(N*f0*TsC-1) < 1e-9, 'N must be an integer');
ctrlEvery = round(TsC/dt);
swSteps   = round(1/(fsw*dt));           % 10 steps per carrier period
assert(mod(ctrlEvery,swSteps)==0 || swSteps==ctrlEvery, 'carrier must divide controller period');

% Pandove RC delays.  q_c(z)=z^-1 q0(z) is the causal q.  Generator loop must be z^-N:
D1  = N-1;          % z^-(N-1) inside 2q - q*q*z^-N
Dt  = N-1-lRC;      % output tap (+1 from q_c) -> total N-l  (Pandove z^-(n-l))
Dfb = lRC;          % feedback delay so that Dt+Dfb+1 = N

%% ============================ 3) MATRICES =================================
Tcl  = (2/3)*[1, -0.5, -0.5; 0, sqrt(3)/2, -sqrt(3)/2];   % amplitude invariant (FIXED)
Tinv = [1, 0; -0.5, sqrt(3)/2; -0.5, -sqrt(3)/2];
assert(norm(Tinv*Tcl*[1;-0.5;-0.5] - [1;-0.5;-0.5]) < 1e-12, 'Clarke pair inconsistent');

%% ============================ 4) STATE & LOGS =============================
t  = (0:dt:Tstop)';  K = numel(t);
nT = floor((K-1)/ctrlEvery) + 1;

if_ab = zeros(2,1);  Vdc = Vdc0;  id = 50;
vg0 = Vs_pk*sin(phase).';  [~,i1] = max(vg0); [~,i2] = min(vg0);
s_abc = zeros(3,1); s_abc(i1) = 1; s_abc(i2) = -1;
ig_ab = Tcl*(s_abc*id);  vpcc = vg0;  vpcc_ab = Tcl*vpcc;

% RC ring buffers
B1 = zeros(3,D1);  Bt = zeros(3,Dt);  Bf = zeros(3,Dfb);
q1h = zeros(3,2);  q2h = zeros(3,2);  uPrev = zeros(3,1);
p1 = 0; pt = 0; pf = 0;

% outer PI / PLL / Vdc filter
vdc_int = I_m_manual;  I_m = I_m_manual;
theta_pll = 0;  omega_pll = w0;  pll_int = 0;
nMA = N/2;  vdcBuf = Vdc0*ones(nMA,1);  pMA = 0;

Vcmd = zeros(3,1);  Vhold = zeros(3,1);  Vff = zeros(3,1);  Vapply = zeros(3,1);
iref = zeros(3,1);  duty = 0.5*ones(3,1);

L = struct();   % controller-rate logs
L.t=zeros(nT,1); L.Vdc=L.t; L.Im=L.t; L.f=L.t; L.th=L.t; L.satflag=L.t; L.clampflag=L.t;
L.vg=zeros(nT,3); L.ig=L.vg; L.ifl=L.vg; L.il=L.vg; L.iref=L.vg; L.e=L.vg; L.Vrc=L.vg; L.Vinv=L.vg;
L.q1=L.vg; L.d1=L.vg; L.q2=L.vg; L.sum2=L.vg; L.tap=L.vg; L.x=L.vg;
nZ = 0;  Z.t=[]; Z.gate=[]; Z.carrier=[]; Z.Vinv=[]; Z.ig=[]; Z.ifl=[];
nzMax = ceil((zoomWin(2)-zoomWin(1))/dt)+2;
Z.t=zeros(nzMax,1); Z.gate=zeros(nzMax,3); Z.carrier=Z.t; Z.Vinv=zeros(nzMax,3); Z.ig=Z.Vinv; Z.ifl=Z.Vinv;

iT = 0;  stopReason = 'completed';  nSat = 0;  nClamp = 0;
tic;
%% ============================ 5) MAIN LOOP ================================
for k = 1:K
    tk = t(k);
    apfOn = tk >= apfEnableTime;
    vgrid = Vs_pk*sin(w0*tk + phase).';
    vg_ab = Tcl*vgrid;
    Rl = Rload;  if tk >= loadStepTime, Rl = Rload/loadStepFactor; end

    % ---------------- controller task every TsC (sample at carrier valley) ----------------
    if mod(k-1, ctrlEvery) == 0
        iT = iT + 1;
        ig_meas = Tinv*ig_ab;   if_meas = Tinv*if_ab;

        % angle
        if useIdealPLL
            theta = mod(w0*tk, 2*pi);  pll_f = f0;
        else
            vn = vg_ab/Vs_pk;                                  % per unit
            theta = theta_pll;                                 % angle belonging to this sample
            qd = vn(1)*cos(theta) + vn(2)*sin(theta);          % = sin(wt - theta): 0 at lock
            pll_int   = pll_int + Ki_pll*TsC*qd;
            omega_pll = w0 + Kp_pll*qd + pll_int;
            theta_pll = mod(theta + TsC*omega_pll, 2*pi);      % predicted angle for next sample
            pll_f = omega_pll/(2*pi);
        end
        U = [sin(theta); sin(theta-2*pi/3); sin(theta+2*pi/3)];

        % Vdc: moving average, outer PI (error = ref - Vdc, grid-current reference => + sign)
        pMA = mod(pMA, nMA) + 1;  vdcBuf(pMA) = Vdc;  Vdc_f = mean(vdcBuf);
        if useOuterPI && apfOn
            ev = Vdc_ref - Vdc_f;
            vdc_int = min(max(vdc_int + Ki_vdc*TsC*ev, ImMin), ImMax);
            I_m = min(max(Kp_vdc*ev + vdc_int, ImMin), ImMax);
        else
            I_m = I_m_manual;
        end
        iref = I_m*U;
        e = iref - ig_meas;

        % ---------------- Pandove modified RC:  S_new = [1 - q z^-N]^2 ----------------
        if ~apfOn
            Vrc = zeros(3,1);  x = zeros(3,1); q1 = x; d1 = x; q2 = x; s2 = x; dtp = x;
        else
            pf = mod(pf, Dfb) + 1;  fb = Bf(:,pf);              % z^-l feedback
            x  = e + rcLeak*fb;
            if any(abs(x) > xClamp), nClamp = nClamp + 1; end
            x  = min(max(x, -xClamp), xClamp);

            q1  = qcoef(1)*x + qcoef(2)*q1h(:,1) + qcoef(3)*q1h(:,2);  q1h = [x, q1h(:,1)];
            p1  = mod(p1, D1) + 1;  d1 = B1(:,p1);  B1(:,p1) = q1;      % z^-(N-1)
            q2  = qcoef(1)*d1 + qcoef(2)*q2h(:,1) + qcoef(3)*q2h(:,2);  q2h = [d1, q2h(:,1)];
            s2  = 2*q1 - q2;                                             % q(2 - q z^-N)
            pt  = mod(pt, Dt) + 1;  dtp = Bt(:,pt);  Bt(:,pt) = s2;      % z^-(N-1-l)
            Bf(:,pf) = dtp;                                              % feedback tap

            Vraw = Kr_num(1)*dtp + Kr_num(2)*uPrev;  uPrev = dtp;        % K(z)
            if any(abs(Vraw) > VrcMax), nSat = nSat + 1; end
            Vrc = min(max(Vraw, -VrcMax), VrcMax);
        end

        if useGridFF && apfOn, Vff = vpcc; else, Vff = zeros(3,1); end
        Vnew = Vrc + Vff;
        if computeDelay >= 1, Vapply = Vhold; Vhold = Vnew; else, Vapply = Vnew; end
        duty = min(max(0.5 + Vapply/max(Vdc,1), 0), 1);

        % logs at controller rate
        il_now = s_abc*id;
        L.t(iT)=tk; L.Vdc(iT)=Vdc; L.Im(iT)=I_m; L.f(iT)=pll_f; L.th(iT)=theta;
        L.vg(iT,:)=vgrid.'; L.ig(iT,:)=ig_meas.'; L.ifl(iT,:)=if_meas.'; L.il(iT,:)=il_now.';
        L.iref(iT,:)=iref.'; L.e(iT,:)=e.'; L.Vrc(iT,:)=Vrc.'; L.Vinv(iT,:)=(Vapply).';
        L.x(iT,:)=x.'; L.q1(iT,:)=q1.'; L.d1(iT,:)=d1.'; L.q2(iT,:)=q2.'; L.sum2(iT,:)=s2.'; L.tap(iT,:)=dtp.';
    end

    % ---------------- PWM: exact on-time inside this dt (carrier valley at tau=0) ----------------
    Tsw = 1/fsw;  tau0 = mod(tk, Tsw)/Tsw;  tau1 = tau0 + dt/Tsw;
    if apfOn
        dd   = duty/2;                                        % gate=1 for tau<d/2 or tau>1-d/2
        on   = max(0, min(tau1, dd) - tau0) + max(0, tau1 - max(tau0, 1-dd));
        frac = min(max(on/(dt/Tsw), 0), 1);                   % on-fraction of the upper switch
        pole = (2*frac - 1)*(Vdc/2);
        Vinv = pole - mean(pole);                             % 3-wire: remove common mode
    else
        frac = zeros(3,1);  Vinv = zeros(3,1);
    end
    vinv_ab = Tcl*Vinv;

    % ---------------- PCC solve with diode-bridge state ----------------
    a = 1/Ls;  rhs0 = (vg_ab - Rs*ig_ab)/Ls;
    if apfOn, a = a + 1/Lf;  rhs0 = rhs0 + (vinv_ab - Rf*if_ab)/Lf; end
    b = 1.5/Lload;
    for it = 1:3
        s_ab = Tcl*s_abc;
        rhs  = rhs0 + (Rl/Lload)*s_ab*id;
        vpcc_ab = (rhs - (b*(s_ab.'*rhs)/(a + b*(s_ab.'*s_ab)))*s_ab)/a;   % Sherman-Morrison
        vp = Tinv*vpcc_ab;
        [~,im] = max(vp); [~,in] = min(vp);
        s_new = zeros(3,1);  s_new(im) = 1;  s_new(in) = -1;
        if all(s_new == s_abc), break; end
        s_abc = s_new;
    end
    vpcc = vp;
    vload = max(1.5*(Tcl*s_abc).'*vpcc_ab, 0);

    % ---------------- integrate (Euler) ----------------
    id = max(id + dt*(vload - Rl*id)/Lload, 0);
    if apfOn
        if_ab = if_ab + dt*(vinv_ab - Rf*if_ab - vpcc_ab)/Lf;
        Vdc   = Vdc - dt*sum(frac.*(Tinv*if_ab))/Cdc;
    else
        if_ab = zeros(2,1);
    end
    ig_ab = Tcl*(s_abc*id) - if_ab;       % KCL slaving (i_load = i_g + i_f)

    if ~isfinite(Vdc) || Vdc < 50 || Vdc > 1500
        stopReason = sprintf('stopped at t=%.4f s: Vdc = %.0f V', tk, Vdc);  break;
    end

    if tk >= zoomWin(1) && nZ < nzMax
        nZ = nZ + 1;  Z.t(nZ)=tk;  Z.gate(nZ,:)=frac.';  Z.carrier(nZ)=1-abs(2*tau0-1);
        Z.Vinv(nZ,:)=Vinv.';  Z.ig(nZ,:)=(Tinv*ig_ab).';  Z.ifl(nZ,:)=(Tinv*if_ab).';
    end
end
runTime = toc;

%% ============================ 6) TRIM ====================================
fn = fieldnames(L);
for q = 1:numel(fn), L.(fn{q}) = L.(fn{q})(1:iT,:); end
fz = fieldnames(Z);
for q = 1:numel(fz), Z.(fz{q}) = Z.(fz{q})(1:nZ,:); end
tc = L.t;

%% ============================ 7) METRICS (Pandove Table-I style) ==========
nc = 10;                                           % integer cycles per window
iBefEnd = find(tc < apfEnableTime-0.01, 1, 'last');
iBef = iBefEnd-nc*N+1 : iBefEnd;
iAft = iT-nc*N+1 : iT;
haveBef = iBef(1) >= 1;  haveAft = iAft(1) >= 1 && tc(end) > apfEnableTime + 0.5;
fmt = @(x) sprintf('%7.2f', x);
fprintf('\n=========== PLL_RC_standalone_v2 report ===========\n');
fprintf('Status: %s   (run time %.1f s)\n', stopReason, runTime);
fprintf('RC saturation events: %d, memory-clamp events: %d (controller ticks)\n', nSat, nClamp);
if haveBef && haveAft
    fprintf('\n%-10s | %-24s | %-24s\n','','BEFORE (APF off)','AFTER (APF + RC)');
    fprintf('%-10s | %7s %7s %7s | %7s %7s %7s\n','','a','b','c','a','b','c');
    thdB = zeros(1,3); thdA = zeros(1,3); irB=thdB; irA=thdB;
    for ph = 1:3
        thdB(ph) = thd_cycles(L.ig(iBef,ph), nc, 50);  thdA(ph) = thd_cycles(L.ig(iAft,ph), nc, 50);
        irB(ph) = sqrt(mean(L.ig(iBef,ph).^2));        irA(ph) = sqrt(mean(L.ig(iAft,ph).^2));
    end
    fprintf('%-10s | %s %s %s | %s %s %s\n','THD  [%]',fmt(thdB(1)),fmt(thdB(2)),fmt(thdB(3)),fmt(thdA(1)),fmt(thdA(2)),fmt(thdA(3)));
    fprintf('%-10s | %s %s %s | %s %s %s\n','Irms [A]',fmt(irB(1)),fmt(irB(2)),fmt(irB(3)),fmt(irA(1)),fmt(irA(2)),fmt(irA(3)));
    pfB = sum(mean(L.vg(iBef,:).*L.ig(iBef,:)))/sum(sqrt(mean(L.vg(iBef,:).^2)).*irB);
    pfA = sum(mean(L.vg(iAft,:).*L.ig(iAft,:)))/sum(sqrt(mean(L.vg(iAft,:).^2)).*irA);
    fprintf('Power factor: before %.3f   after %.3f\n', pfB, pfA);
    fprintf('Vdc at end: %.1f V (ref %.0f V),  I_m at end: %.1f A\n', L.Vdc(end), Vdc_ref, L.Im(end));
    fprintf('Peak |i_f| after: %.1f A\n', max(max(abs(L.ifl(iAft,:)))));
end

results = struct('t',tc,'L',L,'Zoom',Z,'stopReason',stopReason);
assignin('base','PLL_RC_results',results);

%% ============================ 8) PLOTS ===================================
if doPlots
    col = [0.85 0.1 0.1; 0.1 0.6 0.1; 0.1 0.2 0.85];      % a=red b=green c=blue (as Pandove)
    set(0,'DefaultAxesFontSize',10,'DefaultLineLineWidth',1.1);
    ab = {'a','b','c'};

    % --- Fig 1: whole run overview ----------------------------------------------------
    figure('Name','1 Overview','Color','w','Position',[50 50 1100 800]);
    subplot(4,1,1); plot(tc,L.Vdc,'k'); hold on; yline(Vdc_ref,'--r'); grid on; ylabel('V_{dc} [V]');
    title('DC link'); xline(apfEnableTime,':k','APF on');
    subplot(4,1,2); plot(tc,L.Im,'k'); grid on; ylabel('I_m [A]'); title('Outer-loop amplitude I_m'); xline(apfEnableTime,':k');
    subplot(4,1,3); hold on; for ph=1:3, plot(tc,L.ig(:,ph),'Color',col(ph,:)); end
    grid on; ylabel('i_g [A]'); title('Grid currents (APF switched on at the dotted line)'); xline(apfEnableTime,':k');
    subplot(4,1,4); hold on; for ph=1:3, plot(tc,L.ifl(:,ph),'Color',col(ph,:)); end
    grid on; ylabel('i_f [A]'); xlabel('Time [s]'); title('SAPF currents'); xline(apfEnableTime,':k');
    linkaxes(findall(gcf,'Type','axes'),'x');

    % --- Fig 2: switch-on transient --------------------------------------------------
    figure('Name','2 Switch-on transient','Color','w','Position',[80 80 1100 750]);
    w = [apfEnableTime-0.04, apfEnableTime+0.30]; s = tc>=w(1) & tc<=w(2);
    subplot(3,1,1); hold on; for ph=1:3, plot(tc(s),L.ig(s,ph),'Color',col(ph,:)); end
    plot(tc(s),L.iref(s,1),'k--'); grid on; ylabel('i_g [A]'); title('Grid current at switch-on (dashed = i_a^*)'); xline(apfEnableTime,':k');
    subplot(3,1,2); hold on; for ph=1:3, plot(tc(s),L.e(s,ph),'Color',col(ph,:)); end
    grid on; ylabel('error [A]'); title('Tracking error i^* - i_g'); xline(apfEnableTime,':k');
    subplot(3,1,3); hold on; for ph=1:3, plot(tc(s),L.Vrc(s,ph),'Color',col(ph,:)); end
    grid on; ylabel('V_{RC} [V]'); xlabel('Time [s]'); title('RC output (after K(z) and saturation)'); xline(apfEnableTime,':k');
    linkaxes(findall(gcf,'Type','axes'),'x');

    % --- Fig 3: before / after steady state (Pandove Fig. 9/10 style) -------------------
    if haveBef && haveAft
        figure('Name','3 Before vs after','Color','w','Position',[110 110 1200 800]);
        nz = 2*N;  zB = iBefEnd-nz+1:iBefEnd;  zA = iT-nz+1:iT;
        names = {'Grid current i_g','Load current i_L','SAPF current i_f'};
        data  = {L.ig, L.il, L.ifl};
        for r = 1:3
            subplot(3,2,2*r-1); hold on; for ph=1:3, plot(1e3*(tc(zB)-tc(zB(1))),data{r}(zB,ph),'Color',col(ph,:)); end
            grid on; ylabel('[A]'); title([names{r} '  - BEFORE']); if r==3, xlabel('ms'); end
            subplot(3,2,2*r); hold on; for ph=1:3, plot(1e3*(tc(zA)-tc(zA(1))),data{r}(zA,ph),'Color',col(ph,:)); end
            grid on; title([names{r} '  - AFTER']); if r==3, xlabel('ms'); end
        end
        for r=1:3
            a1 = subplot(3,2,2*r-1); a2 = subplot(3,2,2*r);
            yl = [min([ylim(a1) ylim(a2)]) max([ylim(a1) ylim(a2)])]; ylim(a1,yl); ylim(a2,yl);
        end

        % --- Fig 4: spectrum of i_g,a ---------------------------------------------------
        figure('Name','4 Grid current spectrum','Color','w','Position',[140 140 900 450]);
        [hB,mB] = harm_cycles(L.ig(iBef,1), nc, 25);  [hA,mA] = harm_cycles(L.ig(iAft,1), nc, 25);
        bar(hB, [mB mA]); grid on; xlabel('Harmonic order'); ylabel('% of fundamental');
        legend('before (APF off)','after (APF + RC)'); title('Phase-a grid-current harmonics');
    end

    % --- Fig 5: RC internals (phase a) --------------------------------------------------
    figure('Name','5 RC internals','Color','w','Position',[170 170 1100 750]);
    s = tc >= tc(end)-0.2;  tt = tc(s);
    sig = {L.e,'error e';  L.q1,'q(z) output'; L.d1,'z^{-(N-1)} q(z)'; L.sum2,'2q_1 - q_2'; L.tap,'tap before K(z)'; L.Vrc,'V_{RC} [V]'};
    for r = 1:6
        subplot(3,2,r); plot(tt, sig{r,1}(s,1),'Color',col(1,:)); grid on; title(sig{r,2});
        if r>=5, xlabel('Time [s]'); end
    end
    sgtitle('Pandove RC internal signals, phase a, last 0.2 s');

    % --- Fig 6: PWM / inverter detail --------------------------------------------------
    figure('Name','6 PWM detail','Color','w','Position',[200 200 1000 700]);
    zt = 1e3*(Z.t - Z.t(1));  m = zt <= 2;   % first 2 ms of the zoom window
    subplot(3,1,1); plot(zt(m),Z.carrier(m),'k'); hold on; stairs(zt(m),Z.gate(m,1),'Color',col(1,:)); grid on;
    ylabel('carrier / on-fraction'); title('Carrier and phase-a upper-switch on-fraction per 10 us step');
    subplot(3,1,2); hold on; for ph=1:3, plot(zt,Z.Vinv(:,ph),'Color',col(ph,:)); end
    grid on; ylabel('V_{inv} [V]'); title('Inverter phase voltage (3-wire, common mode removed)');
    subplot(3,1,3); hold on; for ph=1:3, plot(zt,Z.ig(:,ph),'Color',col(ph,:)); end
    grid on; ylabel('i_g [A]'); xlabel('ms'); title('Grid current in the same window');
end

%% ============================ LOCAL FUNCTIONS =============================
function thd = thd_cycles(x, nc, hmax)
% THD [%] of x sampled at 200 samples/cycle over nc integer cycles (rectangular window = exact).
    x = x(:);  n = numel(x);
    X = abs(fft(x))/n*2;
    h1 = nc + 1;                              % bin of the fundamental
    hv = 2:min(hmax, floor((n/2)/nc));
    thd = 100*sqrt(sum(X(hv*nc+1).^2))/X(h1);
end

function [h, mag] = harm_cycles(x, nc, hmax)
% Harmonic magnitudes 1..hmax as % of the fundamental.
    x = x(:);  n = numel(x);
    X = abs(fft(x))/n*2;
    h = (1:hmax).';
    mag = 100*X(h*nc+1)/X(nc+1);
    mag(1) = 100;
end
