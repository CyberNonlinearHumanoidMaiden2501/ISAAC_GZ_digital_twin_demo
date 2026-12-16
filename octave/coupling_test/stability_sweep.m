1;
% stability_sweep.m — margin of the old-old (split) ordering vs the
% predictor-corrector (mid) in the linearised two-mass model. New file;
% reads only ../actuator/params*.m.
addpath(fullfile(fileparts(mfilename('fullpath')), '..', 'actuator'));

function tau_fs = spring_torque(th_m, w_m, th_j, w_j, M)
  phi   = th_m/M.N - th_j;
  phid  = w_m/M.N - w_j;
  tau_fs = M.k0*phi + M.d*phid;
end
function dw = rotor_accel(th_m, w_m, tau_em, th_j_t, w_j_t, M)
  tau_fs = spring_torque(th_m, w_m, th_j_t, w_j_t, M);
  dw = (tau_em - tau_fs/M.N)/M.Jm;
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
  f = @(t, tt, ww) [ww; rotor_accel(tt, ww, tau_em, thj + wj*t, wj, M)];
  k1 = f(0,    th, w);
  k2 = f(dt/2, th + dt/2*k1(1), w + dt/2*k1(2));
  k3 = f(dt/2, th + dt/2*k2(1), w + dt/2*k2(2));
  k4 = f(dt,   th + dt*k3(1),   w + dt*k3(2));
  th1 = th + dt/6*(k1(1) + 2*k2(1) + 2*k3(1) + k4(1));
  w1  = w  + dt/6*(k1(2) + 2*k2(2) + 2*k3(2) + k4(2));
end
function [th_j1, w_j1] = link_step(th_j, w_j, tau_J, M, dt)
  a = tau_J/M.Jl;
  w_j1 = w_j + dt*a;
  th_j1 = th_j + dt*w_j1;
end
function [thj_h, wj_h] = run(scheme, x0, M, dt, n)
  thm=x0(1); wm=x0(2); thj=x0(3); wj=x0(4);
  alpha = M.vel_alpha; thj_prev = thj; wj_obs = 0;
  thj_h=zeros(n,1); wj_h=zeros(n,1);
  for k=1:n
    if k>1
      wraw = (thj - thj_prev)/dt;
      wj_obs = alpha*wraw + (1-alpha)*wj_obs;
    end
    thj_prev = thj;
    switch scheme
      case 'split'
        tau_fs0 = spring_torque(thm, wm, thj, wj_obs, M);
        [thm, wm] = rotor_rk4_frozen(thm, wm, 0, thj, wj_obs, M, dt);
        [thj, wj] = link_step(thj, wj, tau_fs0, M, dt);
      case 'mid'
        [thm1, wm1] = rotor_rk4_moving(thm, wm, 0, thj, wj_obs, M, dt);
        thm_mid = 0.5*(thm+thm1); wm_mid = 0.5*(wm+wm1);
        thj_mid = thj + 0.5*dt*wj_obs; wj_mid = wj_obs;
        tau_fs_m = spring_torque(thm_mid, wm_mid, thj_mid, wj_mid, M);
        thm = thm1; wm = wm1;
        [thj, wj] = link_step(thj, wj, tau_fs_m, M, dt);
      case 'seq'
        [thm1, wm1] = rotor_rk4_frozen(thm, wm, 0, thj, wj_obs, M, dt);
        tau_fs1 = spring_torque(thm1, wm1, thj, wj_obs, M);
        thm = thm1; wm = wm1;
        [thj, wj] = link_step(thj, wj, tau_fs1, M, dt);
    end
    thj_h(k)=thj; wj_h(k)=wj;
  end
end
function [g, ok] = growth(scheme, M, dt)
  Jmr = M.Jm*M.N^2; phi0 = 1e-4;
  th_j0 = -phi0*Jmr/(Jmr+M.Jl); th_m0 = M.N*phi0*M.Jl/(Jmr+M.Jl);
  x0 = [th_m0; 0; th_j0; 0];
  n = round(2/dt);
  [~, wj] = run(scheme, x0, M, dt, n);
  t = (1:n)'*dt;
  r1 = sqrt(mean(wj((t>=0.05)&(t<0.15)).^2));
  r2 = sqrt(mean(wj(t>=t(end)-0.1).^2));
  g = r2/max(r1,1e-300);
  ok = all(isfinite(wj));
  if ~ok, g = Inf; end
end

base = params_mech('w', 6);
base.Jl = 2.576e-4; base.vel_alpha = 0.09; base.d = 6.25; base.k2 = 0;
base.pC = 0; base.pv = 0; base.tau_g = 0;

fprintf('growth ratio (late/early rms; <1 stable, >1 unstable, Inf blow-up)\n');
fprintf('\n-- Jl sweep (dt=1e-4) --\n');
fprintf('%12s %10s %10s %10s\n','Jl','split','mid','seq');
for Jl = [1e-4 2e-4 2.576e-4 5e-4 1e-3 1e-2]
  M = base; M.Jl = Jl;
  [gs,~] = growth('split', M, 1e-4);
  [gm,~] = growth('mid', M, 1e-4);
  [gq,~] = growth('seq', M, 1e-4);
  fprintf('%12.3e %10.2e %10.2e %10.2e\n', Jl, gs, gm, gq);
end
fprintf('\n-- alpha sweep (Jl=2.576e-4) --\n');
fprintf('%12s %10s %10s %10s\n','alpha','split','mid','seq');
for a = [0.03 0.05 0.09 0.2 0.5 1.0]
  M = base; M.vel_alpha = a;
  [gs,~] = growth('split', M, 1e-4);
  [gm,~] = growth('mid', M, 1e-4);
  [gq,~] = growth('seq', M, 1e-4);
  fprintf('%12.2f %10.2e %10.2e %10.2e\n', a, gs, gm, gq);
end
fprintf('\n-- dt sweep (Jl=2.576e-4) --\n');
fprintf('%12s %10s %10s %10s\n','dt','split','mid','seq');
for dt = [5e-5 1e-4 1.5e-4 2e-4 2.5e-4]
  M = base;
  [gs,~] = growth('split', M, dt);
  [gm,~] = growth('mid', M, dt);
  [gq,~] = growth('seq', M, dt);
  fprintf('%12.2e %10.2e %10.2e %10.2e\n', dt, gs, gm, gq);
end
fprintf('\n-- d sweep (Jl=2.576e-4) --\n');
fprintf('%12s %10s %10s %10s\n','d','split','mid','seq');
for d = [1 3 6.25 12]
  M = base; M.d = d;
  [gs,~] = growth('split', M, 1e-4);
  [gm,~] = growth('mid', M, 1e-4);
  [gq,~] = growth('seq', M, 1e-4);
  fprintf('%12.2f %10.2e %10.2e %10.2e\n', d, gs, gm, gq);
end
