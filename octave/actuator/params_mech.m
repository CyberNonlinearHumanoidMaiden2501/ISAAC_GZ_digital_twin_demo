% params_mech.m — mechanical-stage parameters: two-mass flexspline + joint
% friction, per joint. Extends the electrical params (Jm, N shared).
%
% PROVENANCE:
%   [L] Gnad et al. 2026 friction table (docs/sources/literature/
%       friction_table.xlsx): UR5e mean of two robots, w.r.t. the gearbox
%       output. pv viscous (N·m·s/rad), pC Coulomb (Nm) per joint:
%         joint:     1      2      3      4      5      6
%         pv:     13.9    8.9    8.92   1.26   1.59   1.39
%         pC:      8.58  12.94   9.56   2.24   2.08   2.13
%   [L] flexspline stiffness, EXTRACTED 2026-12-10 from the Madsen thesis
%       figures (the extraction was abandoned 2026-11-25 — plots only, no
%       numeric readout; since completed):
%         k0 = 4.7e4 Nm/rad,  k2 = 1.8e10 Nm/rad^3   (both joint groups)
%       Sanity: the patent anchor k1 ~ 42 Nm/mrad ~ 4.2e4 Nm/rad sits
%       ~12 % below the extracted k0 (consistent band); the earlier [E]
%       seeds (1.5e4 / 8e3) and the s_fac/phi_ref derivation are retired.
%   [E] Jl: representative EFFECTIVE link inertia about the joint axis —
%       pose-dependent in reality; Gnad Table 2 has the full rigid-body set
%       for the 1.3 integrated stage.
%   [L] Coulomb smoothing eps = 1e-3 (the literature value; the Octave
%       reference uses it). The Gazebo plugin config still carries the
%       0.05 DART-exchange workaround — the literature value reproduced a
%       low-speed stick-slip limit cycle in the 1 kHz DART exchange
%       (2.3 finding); revisit if the physics engine changes. Note: the
%       smoothed form has NO stiction band — static equilibrium sits at
%       tau_fs = tau_g, not tau_g +- pC. True stiction is a later
%       refinement (with asymmetric Coulomb).
%   [E] flexspline damping: modal damping ratio zeta = 0.15 on the two-mass
%       mode — d = 2*zeta*sqrt(k0*J_eff) with J_eff = Jm_r*Jl/(Jm_r+Jl)
%       (the series-combined inertia). No published anchor exists (the
%       thesis models hysteresis, not a viscous ratio). zeta was raised
%       from 0.03 to 0.15 on 2026-12-11: at 0.03 the plant demonstrated
%       violent vibration with the extracted stiffness. With the extracted
%       k0 the modal d = 40.9 (J1-3) / 6.25 (wrists) N·m·s/rad — the
%       values the plugin config should carry.
function M = params_mech(joint_group, joint_idx)
  M = params(joint_group);               % Jm, N, p, ... (electrical stage)
  pv = [13.9 8.9 8.92 1.26 1.59 1.39];  % [L] Gnad viscous, N·m·s/rad
  pC = [8.58 12.94 9.56 2.24 2.08 2.13];% [L] Gnad Coulomb, Nm
  M.pv = pv(joint_idx);
  M.pC = pC(joint_idx);
  if strcmp(joint_group, 'j1')
    M.Jl = 1.0;                          % [E] effective link inertia, kg m^2
  else
    M.Jl = 0.01;                         % [E]
  end
  M.k0      = 4.7e4;                     % [L] Madsen figures, extracted 2026-12-10
  M.k2      = 1.8e10;                    % [L] cubic term, Nm/rad^3 (same extraction)
  Jm_r      = M.Jm*M.N^2;                % rotor reflected to the joint side
  M.zeta    = 0.15;                      % [E] two-mass mode damping ratio
  M.d       = 2*M.zeta*sqrt(M.k0*Jm_r*M.Jl/(Jm_r + M.Jl));  % N·m·s/rad
  M.pv_m    = 0;                         % motor-side friction (Madsen form
  M.pC_m    = 0;                         %   later) — joint-side [L] is primary
  M.tau_g   = 0;                         % gravity load on the link (test input)
  M.eps     = 1e-3;                      % [L] literature Coulomb smoothing width
end
