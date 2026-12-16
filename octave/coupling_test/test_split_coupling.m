1;
% test_split_coupling.m — verify the split-coupling instability and the
% predictor-corrector / mid-point fix in the existing Octave reference.
%
% NEW TEST SETUP (2026-12-16). Does not modify anything in ../actuator:
% it only reads params.m, params_mech.m, two_mass.m and rk4_mech.m from
% there via addpath.
%
% The Gazebo plant today (actuator_dynamics.cpp PreUpdate) does:
%   1. StepJoint: rotor RK4 with the link state FROZEN at the start of tick
%   2. tau_fs computed from the NEW rotor state and the OLD link state
%   3. tauJ = tau_fs - friction applied to DART for the tick
% The link velocity used for the spring damping is the EMA-differentiated
% wJObs (vel_alpha 0.09), not the instantaneous velocity.
%
% Schemes compared (all at the 10 kHz world step dt = 1e-4):
%   full  — monolithic: existing rk4_mech (rotor + link integrated together)
%   split — old rotor-old link: rotor frozen-link RK4, tauJ from the OLD states
%   seq   — the CURRENT Gazebo plant: rotor frozen-link RK4, then tauJ from
%           the NEW rotor + OLD link (Gauss-Seidel)
%   mid   — the proposed fix: rotor RK4 with the link MOVING linearly across
%           the stages, then tauJ evaluated at the predicted mid-step state
%           (mid-point / predictor-corrector)
%
% The wrist_3 case (bare link Jl = 2.576e-4, omega*dt = 1.35) is the one
% that showed the ~3.3 kHz jitter in Gazebo on 2026-12-15.

addpath(fullfile(fileparts(mfilename('fullpath')), '..', 'actuator'));

% ---------------------------------------------------------------- helpers
function tau_fs = spring_torque(th_m, w_m, th_j, w_j, M)
  phi   = th_m/M.N - th_j;
  phid  = w_m/M.N - w_j;
  tau_fs = M.k0*phi + M.k2*phi^3 + M.d*phid;
end

function tau_f = friction_plant(w_obs, tau_fs, M, fric_mode)
  % Exact plugin law: 'smoothed' = Octave two_mass form; 'stiction' = the
  % re-enabled Stribeck stick regime (stiction.ratio 1.3, vs 0.01 rad/s).
  if strcmp(fric_mode, 'smoothed')
    tau_f = M.pC*tanh(w_obs/M.eps) + M.pv*w_obs;
  else
    pCs = M.stiction_ratio * M.pC;
    if abs(w_obs) < M.stiction_vs
      tau_f = min(max(tau_fs, -pCs), pCs);
    else
      stribeck = M.pC + (pCs - M.pC) * exp(-(w_obs/M.stiction_vs)^2);
      tau_f = stribeck*tanh(w_obs/M.eps) + M.pv*w_obs;
    end
  end
end

function dw = rotor_accel(th_m, w_m, tau_em, th_j_t, w_j_t, M)
  tau_fs = spring_torque(th_m, w_m, th_j_t, w_j_t, M);
  dw = (tau_em - tau_fs/M.N - M.pC_m*tanh(w_m/M.eps) - M.pv_m*w_m)/M.Jm;
end

function [th1, w1] = rotor_rk4_frozen(th, w, tau_em, thj, wj, M, dt)
  f = @(tt, ww) [ww; rotor_accel(tt, ww, tau_em, thj, wj, M)];
  k1 = f(th, w);
  k2 = f(th + dt/2*k1(1), w + dt/2*k1(2));
  k3 = f(th + dt/2*k2(1), w + dt/2*k2(2));
  k4 = f(th + dt*k3(1),   w + dt*k3(2));
  th1 = th + dt/6*(k1(1) + 2*k2(1) + 2*k3(1) + k4(1));
  w1  = w  + dt/6*(k1(2) + 2*k2(2) + 2*k3(2) + k4(2));
end

function [th1, w1] = rotor_rk4_moving(th, w, tau_em, thj, wj, M, dt)
  % link moves linearly across the step: th_j(t) = thj + wj*t, w_j = wj
  f = @(t, tt, ww) [ww; rotor_accel(tt, ww, tau_em, thj + wj*t, wj, M)];
  k1 = f(0,    th, w);
  k2 = f(dt/2, th + dt/2*k1(1), w + dt/2*k1(2));
  k3 = f(dt/2, th + dt/2*k2(1), w + dt/2*k2(2));
  k4 = f(dt,   th + dt*k3(1),   w + dt*k3(2));
  th1 = th + dt/6*(k1(1) + 2*k2(1) + 2*k3(1) + k4(1));
  w1  = w  + dt/6*(k1(2) + 2*k2(2) + 2*k3(2) + k4(2));
end

function [th_j1, w_j1] = link_step(th_j, w_j, tau_J, M, dt)
  % DART-like semi-implicit Euler step of the link under a constant torque
  a = (tau_J - M.tau_g)/M.Jl;
  w_j1 = w_j + dt*a;
  th_j1 = th_j + dt*w_j1;
end

function S = sim_scheme(scheme, x0, tau_em, M, dt, n, fric_mode)
  thm = x0(1); wm = x0(2); thj = x0(3); wj = x0(4);
  S.thj = zeros(n,1); S.wj = zeros(n,1);
  S.thm = zeros(n,1); S.wm = zeros(n,1);
  % The Gazebo plant uses the EMA-differentiated joint velocity wJObs for
  % the spring damping / friction (T6.1), not the instantaneous w_j.
  alpha = M.vel_alpha;
  thj_prev = thj;
  wj_obs = 0;
  for k = 1:n
    if k > 1
      wraw = (thj - thj_prev)/dt;
      wj_obs = alpha*wraw + (1 - alpha)*wj_obs;
    end
    thj_prev = thj;
    switch scheme
      case 'full'
        x = rk4_mech([thm; wm; thj; wj], tau_em, M, dt);
        thm = x(1); wm = x(2); thj = x(3); wj = x(4);
      case 'split'
        tau_fs0 = spring_torque(thm, wm, thj, wj_obs, M);
        tauJ = tau_fs0 - friction_plant(wj_obs, tau_fs0, M, fric_mode);
        [thm, wm] = rotor_rk4_frozen(thm, wm, tau_em, thj, wj_obs, M, dt);
        [thj, wj] = link_step(thj, wj, tauJ, M, dt);
      case 'seq'                       % the current plugin ordering
        [thm1, wm1] = rotor_rk4_frozen(thm, wm, tau_em, thj, wj_obs, M, dt);
        tau_fs1 = spring_torque(thm1, wm1, thj, wj_obs, M);
        tauJ = tau_fs1 - friction_plant(wj_obs, tau_fs1, M, fric_mode);
        thm = thm1; wm = wm1;
        [thj, wj] = link_step(thj, wj, tauJ, M, dt);
      case 'mid'                       % predictor-corrector / mid-point
        [thm1, wm1] = rotor_rk4_moving(thm, wm, tau_em, thj, wj_obs, M, dt);
        thm_mid = 0.5*(thm + thm1); wm_mid = 0.5*(wm + wm1);
        thj_mid = thj + 0.5*dt*wj_obs;  wj_mid = wj_obs;
        tau_fs_mid = spring_torque(thm_mid, wm_mid, thj_mid, wj_mid, M);
        tauJ = tau_fs_mid - friction_plant(wj_mid, tau_fs_mid, M, fric_mode);
        thm = thm1; wm = wm1;
        [thj, wj] = link_step(thj, wj, tauJ, M, dt);
      otherwise
        error('unknown scheme %s', scheme);
    end
    S.thj(k) = thj; S.wj(k) = wj; S.thm(k) = thm; S.wm(k) = wm;
  end
end

function report(tag, S, M, dt)
  wj = S.wj; n = length(wj);
  t = (1:n)'*dt;
  w1 = (t >= 0.05) & (t < 0.15);
  w2 = (t >= t(end)-0.1);
  r1 = sqrt(mean(wj(w1).^2));
  r2 = sqrt(mean(wj(w2).^2));
  tail = wj(w2);
  m = length(tail);
  X = abs(fft(tail - mean(tail)));
  [~, ii] = max(X(2:floor(m/2)));
  fpeak = ii/(m*dt);
  phi_end = S.thm(end)/M.N - S.thj(end);
  fprintf('  %-8s  rms[0.05,0.15]=%.3e  rms[late]=%.3e  ratio=%.3e  f_peak=%6.0f Hz  phi_end=%.3e\n', ...
          tag, r1, r2, r2/max(r1,1e-300), fpeak, phi_end);
end

% ------------------------------------------------------------ parameters
M0 = params_mech('w', 6);      % wrist_3 friction table (pC 2.13, pv 1.39)
M0.Jl = 2.576e-4;              % URDF wrist_3_link I_zz (bare link)
M0.vel_alpha = 0.09;           % T6.1 EMA differentiation alpha (plugin config)
% M0.d stays 6.25 (plugin config value, computed for Jl=0.01 by params_mech)
Jmr = M0.Jm * M0.N^2;
w_ar  = sqrt(M0.k0/M0.Jl);
w_res = sqrt(M0.k0*(Jmr + M0.Jl)/(Jmr*M0.Jl));
fprintf('wrist_3-like: Jl = %.3e, Jm*N^2 = %.4f, k0 = %.0f, k2 = %.3g, d = %.2f\n', ...
        M0.Jl, Jmr, M0.k0, M0.k2, M0.d);
fprintf('  two-mass mode: anti-res %.0f Hz, res %.0f Hz; omega*dt = %.2f at dt=%.0e\n', ...
        w_ar/(2*pi), w_res/(2*pi), w_res*M0.dt, M0.dt);

dt = M0.dt;
n  = 20000;                    % 2 s

% ---- Test 1: linear two-mass, wrist_3 bare link ----------------------
fprintf('\n== Test 1: linearised two-mass (wrist_3 bare link; k2=0, friction off) ==\n');
M = M0; M.k2 = 0; M.pC = 0; M.pv = 0; M.tau_g = 0;
phi0 = 1e-4;
th_j0 = -phi0*Jmr/(Jmr + M.Jl);
th_m0 =  M.N*phi0*M.Jl/(Jmr + M.Jl);
x0 = [th_m0; 0; th_j0; 0];
for scheme = {'full', 'split', 'seq', 'mid'}
  S = sim_scheme(scheme{1}, x0, 0, M, dt, n, 'smoothed');
  report(scheme{1}, S, M, dt);
end

% ---- Test 2: nonlinear spring (k2 on), no friction -------------------
fprintf('\n== Test 2: stiffening spring k2 on (wrist_3 bare link; friction off, phi0=5e-4) ==\n');
M = M0; M.pC = 0; M.pv = 0; M.tau_g = 0;
phi0 = 5e-4;
th_j0 = -phi0*Jmr/(Jmr + M.Jl);
th_m0 =  M.N*phi0*M.Jl/(Jmr + M.Jl);
x0 = [th_m0; 0; th_j0; 0];
for scheme = {'full', 'split', 'seq', 'mid'}
  S = sim_scheme(scheme{1}, x0, 0, M, dt, n, 'smoothed');
  report(scheme{1}, S, M, dt);
end

% ---- Test 3: control — generic wrist inertia (params_mech default) ---
fprintf('\n== Test 3: control, generic wrist Jl=0.01 (omega*dt small) ==\n');
M = params_mech('w', 6);       % Jl = 0.01, d = 6.25
M.vel_alpha = 0.09;
M.k2 = 0; M.pC = 0; M.pv = 0; M.tau_g = 0;
Jmr3 = M.Jm*M.N^2;
phi0 = 1e-4;
th_j0 = -phi0*Jmr3/(Jmr3 + M.Jl);
th_m0 =  M.N*phi0*M.Jl/(Jmr3 + M.Jl);
x0 = [th_m0; 0; th_j0; 0];
for scheme = {'full', 'split', 'seq', 'mid'}
  S = sim_scheme(scheme{1}, x0, 0, M, dt, n, 'smoothed');
  report(scheme{1}, S, M, dt);
end

% ---- Test 4: control — shoulder joint (Jl=1.0, d=40.9) ---------------
fprintf('\n== Test 4: control, shoulder Jl=1.0 (omega*dt tiny) ==\n');
M = params_mech('j1', 2);
M.vel_alpha = 0.09;
M.k2 = 0; M.pC = 0; M.pv = 0; M.tau_g = 0;
Jmr4 = M.Jm*M.N^2;
phi0 = 1e-4;
th_j0 = -phi0*Jmr4/(Jmr4 + M.Jl);
th_m0 =  M.N*phi0*M.Jl/(Jmr4 + M.Jl);
x0 = [th_m0; 0; th_j0; 0];
for scheme = {'full', 'split', 'seq', 'mid'}
  S = sim_scheme(scheme{1}, x0, 0, M, dt, n, 'smoothed');
  report(scheme{1}, S, M, dt);
end

% ---- Test 5: exact plugin stiction (stick regime), wrist_3, gravity load
fprintf('\n== Test 5: exact plugin stiction, wrist_3, tau_g=10 Nm ==\n');
M = M0; M.tau_g = 10; M.stiction_ratio = 1.3; M.stiction_vs = 0.01;
pCs = M.stiction_ratio*M.pC;
tauFs_eq = M.tau_g + pCs;                 % stick equilibrium: tauJ = tauFs - pCs = tau_g
phi_eq = fzero(@(ph) M.k0*ph + M.k2*ph^3 - tauFs_eq, [0 1e-3]);
x0 = [M.N*phi_eq; 0; 0; 0];
tau_em = tauFs_eq/M.N;
n5 = 5000;                                 % 0.5 s
for scheme = {'full', 'split', 'seq', 'mid'}
  if strcmp(scheme{1}, 'full')
    S = sim_scheme('full', x0, tau_em, M, dt, n5, 'smoothed');
    report([scheme{1} '/smoo'], S, M, dt);
  else
    S = sim_scheme(scheme{1}, x0, tau_em, M, dt, n5, 'stiction');
    report([scheme{1} '/stic'], S, M, dt);
  end
end
% perturbed hold (nonzero initial link velocity): does the instability appear?
fprintf('\n== Test 5b: same, perturbed w_j0 = 0.02 rad/s ==\n');
x0p = [M.N*phi_eq; 0; 0; 0.02];
for scheme = {'full', 'split', 'seq', 'mid'}
  if strcmp(scheme{1}, 'full')
    S = sim_scheme('full', x0p, tau_em, M, dt, n5, 'smoothed');
    report([scheme{1} '/smoo'], S, M, dt);
  else
    S = sim_scheme(scheme{1}, x0p, tau_em, M, dt, n5, 'stiction');
    report([scheme{1} '/stic'], S, M, dt);
  end
end

fprintf('\ndone.\n');
