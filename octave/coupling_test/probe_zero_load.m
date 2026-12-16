1;
% probe_zero_load.m — wrist_3-like zero-gravity hold with the exact plugin
% stiction law (stick threshold vs = 0.01, pCs = 1.3*pC = 2.77 Nm),
% tau_g = 0, tau_em = 0. Tests whether the stick/kinetic switching alone
% sustains a limit cycle, for the split (old-old) and mid schemes.
addpath(fullfile(fileparts(mfilename('fullpath')), '..', 'actuator'));

function tau_fs = spring_torque(th_m, w_m, th_j, w_j, M)
  phi   = th_m/M.N - th_j;
  phid  = w_m/M.N - w_j;
  tau_fs = M.k0*phi + M.k2*phi^3 + M.d*phid;
end
function tau_f = fric_plant(w_obs, tau_fs, M)
  pCs = M.stiction_ratio * M.pC;
  if abs(w_obs) < M.stiction_vs
    tau_f = min(max(tau_fs, -pCs), pCs);
  else
    st = M.pC + (pCs - M.pC)*exp(-(w_obs/M.stiction_vs)^2);
    tau_f = st*tanh(w_obs/M.eps) + M.pv*w_obs;
  end
end
function dw = rotor_accel(th_m, w_m, tau_em, th_j_t, w_j_t, M)
  tau_fs = spring_torque(th_m, w_m, th_j_t, w_j_t, M);
  dw = (tau_em - tau_fs/M.N)/M.Jm;
end
function [th1, w1] = rk4_frozen(th, w, tau_em, thj, wj, M, dt)
  f = @(tt, ww) [ww; rotor_accel(tt, ww, tau_em, thj, wj, M)];
  k1=f(th,w); k2=f(th+dt/2*k1(1),w+dt/2*k1(2)); k3=f(th+dt/2*k2(1),w+dt/2*k2(2)); k4=f(th+dt*k3(1),w+dt*k3(2));
  th1=th+dt/6*(k1(1)+2*k2(1)+2*k3(1)+k4(1)); w1=w+dt/6*(k1(2)+2*k2(2)+2*k3(2)+k4(2));
end
function [th1, w1] = rk4_moving(th, w, tau_em, thj, wj, M, dt)
  f = @(t, tt, ww) [ww; rotor_accel(tt, ww, tau_em, thj+wj*t, wj, M)];
  k1=f(0,th,w); k2=f(dt/2,th+dt/2*k1(1),w+dt/2*k1(2)); k3=f(dt/2,th+dt/2*k2(1),w+dt/2*k2(2)); k4=f(dt,th+dt*k3(1),w+dt*k3(2));
  th1=th+dt/6*(k1(1)+2*k2(1)+2*k3(1)+k4(1)); w1=w+dt/6*(k1(2)+2*k2(2)+2*k3(2)+k4(2));
end
function [thj1, wj1] = link_step(thj, wj, tauJ, M, dt)
  a = tauJ/M.Jl; wj1 = wj + dt*a; thj1 = thj + dt*wj1;
end
function [wjh, thjh, taus] = run(scheme, x0, tau_em, M, dt, n)
  thm=x0(1); wm=x0(2); thj=x0(3); wj=x0(4);
  alpha=M.vel_alpha; thjp=thj; wjo=0;
  wjh=zeros(n,1); thjh=zeros(n,1); taus=zeros(n,1);
  for k=1:n
    if k>1
      wraw=(thj-thjp)/dt; wjo=alpha*wraw+(1-alpha)*wjo;
    end
    thjp=thj;
    switch scheme
      case 'split'
        tfs=spring_torque(thm,wm,thj,wjo,M);
        tauJ=tfs-fric_plant(wjo,tfs,M);
        [thm,wm]=rk4_frozen(thm,wm,tau_em,thj,wjo,M,dt);
        [thj,wj]=link_step(thj,wj,tauJ,M,dt);
      case 'seq'
        [thm1,wm1]=rk4_frozen(thm,wm,tau_em,thj,wjo,M,dt);
        tfs=spring_torque(thm1,wm1,thj,wjo,M);
        tauJ=tfs-fric_plant(wjo,tfs,M);
        thm=thm1; wm=wm1;
        [thj,wj]=link_step(thj,wj,tauJ,M,dt);
      case 'mid'
        [thm1,wm1]=rk4_moving(thm,wm,tau_em,thj,wjo,M,dt);
        tfm=spring_torque(0.5*(thm+thm1),0.5*(wm+wm1),thj+0.5*dt*wjo,wjo,M);
        tauJ=tfm-fric_plant(wjo,tfm,M);
        thm=thm1; wm=wm1;
        [thj,wj]=link_step(thj,wj,tauJ,M,dt);
    end
    wjh(k)=wj; thjh(k)=thj; taus(k)=spring_torque(thm,wm,thj,wjo,M);
  end
end

M = params_mech('w',6); M.Jl=2.576e-4; M.vel_alpha=0.09;
M.stiction_ratio=1.3; M.stiction_vs=0.01; M.tau_g=0;
Jmr=M.Jm*M.N^2; dt=1e-4; n=20000;
phi0=1e-4;
th_j0=-phi0*Jmr/(Jmr+M.Jl); th_m0=M.N*phi0*M.Jl/(Jmr+M.Jl);
x0=[th_m0;0;th_j0;0];
function report_probe(tag, wj, tfs, dt)
  n=length(wj); t=(1:n)'*dt;
  r1=sqrt(mean(wj((t>=0.05)&(t<0.15)).^2)); r2=sqrt(mean(wj(t>t(end)-0.1).^2));
  tail=wj(t>t(end)-0.1); m=length(tail);
  X=abs(fft(tail-mean(tail))); [~,ii]=max(X(2:floor(m/2))); fp=ii/(m*dt);
  fprintf('%-22s rms[0.05,0.15]=%.3e rms[late]=%.3e tfs_rms_late=%.3e max|wj|late=%.3e f_peak=%.0f Hz\n', ...
          tag, r1, r2, sqrt(mean(tfs(t>t(end)-0.1).^2)), max(abs(wj(t>t(end)-0.1))), fp);
end

for scheme={'split','seq','mid'}
  [wj,thj,tfs]=run(scheme{1},x0,0,M,dt,n);
  report_probe(scheme{1}, wj, tfs, dt);
end
for vs = [1e-3 1e-9]
  Mv = M; Mv.stiction_vs = vs;
  [wj,thj,tfs]=run('split',x0,0,Mv,dt,n);
  report_probe(sprintf('split vs=%.0e', vs), wj, tfs, dt);
end
for eps = [1e-3 3e-3 1e-2 5e-2]
  Mv = M; Mv.eps = eps;
  [wj,thj,tfs]=run('split',x0,0,Mv,dt,n);
  report_probe(sprintf('split eps=%.0e', eps), wj, tfs, dt);
end
Mv = M; Mv.pC = 0; Mv.pv = 0;
[wj,thj,tfs]=run('split',x0,0,Mv,dt,n);
report_probe('split friction off', wj, tfs, dt);
