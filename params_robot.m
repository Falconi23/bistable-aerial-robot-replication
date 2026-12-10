function p = params_robot()
%% =========================================================
%  params_robot.m  -  Physical parameters of the bimodal robot
%  Paper: Jia et al., IEEE/ASME Trans. Mechatron., 31(1), 2026
%
%  Returns a struct (no clear/clc, no globals): every script receives it as
%  an argument, so nothing depends on the base workspace.
%
%  Source tags:
%    [Tab. I]   value read from Table I of the paper
%    [Sec/Eq]   value quoted in the text
%    [ASSUMED]  NOT in the paper: our choice, to be declared in the report
% =========================================================

%% 1. PHYSICAL CONSTANTS
p.g   = 9.81;     % [m/s^2]
p.rho = 1.225;    % [kg/m^3]  sea-level ISA air

%% 2. MASS AND INERTIA
p.m      = 38.8e-3;   % [kg]  [Tab. I]  (abstract: "39 g")
p.m_PL   = 47.4e-3;   % [kg]  [Sec. V-F] mass the authors use for power loading
                      %       (47.4/4.63 = 10.24 g/W, 47.4/6.67 = 7.11 g/W) -> inconsistent with 38.8 g
p.Iz = 580e-6;        % [kg m^2]  [Tab. I] yaw
p.Iy =  24e-6;        % [kg m^2]  [Tab. I] pitch
% Ix is NOT in Table I. For a quasi-planar body (wings in the xb-yb plane) the
% perpendicular-axis theorem gives Iz ~ Ix + Iy  ->  Ix ~ Iz - Iy.
p.Ix = p.Iz - p.Iy;   % [kg m^2]  [ASSUMED]
p.I_body = diag([p.Ix, p.Iy, p.Iz]);

%% 3. WING GEOMETRY  -  Eq. (1), Fig. 4
p.wing_span  = 0.250;              % [m]  [Tab. I] Sw = 25 x 6.5 cm^2
p.wing_chord = 0.065;              % [m]  [Tab. I]
p.S_w        = p.wing_span * p.wing_chord;   % [m^2] area of ONE wing
p.psi        = deg2rad(16);        % [rad] [Tab. I] total dihedral (psi/2 = 8 deg per wing, Fig. 4)
p.theta_minus = deg2rad(-15.5);    % [rad] [Tab. I] default (most back-swept) sweep
p.theta_plus  = deg2rad(+15.5);    % [rad] [Tab. I] maximum forward sweep
p.l_span     = 0.15;               % [m]  [Tab. I] distance left-wing CoP <-> reversal joint
% CoP at the spanwise centre (Sec. III-D) and l_span from the joint
% -> wing root is l_span - span/2 = 2.5 cm from the joint.
p.wing_root  = p.l_span - p.wing_span/2;     % [m]  [derived from Tab. I]

%% 4. REVOLVING MODE AND REVERSAL JOINT  -  Sec. III-C
p.beta_w = deg2rad(19);            % [rad] [Tab. I] wing pitch in revolving mode
% Values REPORTED in the paper (for comparison only: they are RECOMPUTED by
% design_reversal_joint.m by solving Eq. (3)-(4)).
p.j_paper     = [0.05; 0.96; 0.09];    % [-]  [Sec. III-C] (norm 0.966: likely typo 0.96 -> 0.99)
p.gamma_paper = deg2rad(-142);         % [rad] [Sec. III-C] (Sec. III-D also says "-199 deg": typo)
p.theta_crit_paper = deg2rad(2.7);     % [rad] [Sec. III-D] bistability threshold (model)
p.theta_crit_exp   = deg2rad(-0.8);    % [rad] [Sec. V-A]   measured threshold (Fig. 6a)

%% 5. TAIL  -  Eq. (8)
p.tail_span  = 0.110;              % [m]  [Tab. I] St = 11 x 4.2 cm^2
p.tail_chord = 0.042;              % [m]  [Tab. I]
p.S_t        = p.tail_span * p.tail_chord;
p.l_t        = 0.103;              % [m]  [Tab. I] tail CoP <-> CoM distance along xb
p.beta_t     = deg2rad(30);        % [rad] [Tab. I] tail pitch (negative w.r.t. body, Sec. III-B)

%% 6. MEASURED FLIGHT CONDITIONS  -  Sec. V
p.U_cruise     = 5.2;              % [m/s] [Sec. V-B] 5.2 +/- 0.7 m/s
p.alpha_cruise = deg2rad(18);      % [rad] [Sec. V-B] mean pitch/AoA in cruise
p.U_tunnel     = 4.8;              % [m/s] [Sec. V-A] wind-generator speed
p.alpha_tunnel = deg2rad([10 15 20]);  % [rad] [Sec. V-A]
p.theta_tunnel = deg2rad([-15.5 -7.6 -1.3 10.4 13.8]);  % [rad] [Sec. V-A]
p.yaw_rate_hover  = 16;            % [rad/s] [Sec. V-D] measured in revolving flight
p.yaw_rate_sim0   = 20;            % [rad/s] [Sec. IV-B] initial condition of the authors' simulation
p.P_hover = 6.67;                  % [W] [Sec. V-F]
p.P_fwd   = 4.63;                  % [W] [Sec. V-F]

%% 7. PARAMETERS NOT GIVEN IN THE PAPER (extension simulations only)
% Inertia of left wing + motor + propeller about the axis j. The axis is almost
% parallel to the leading edge -> only chordwise distances matter.
% Estimate: wing ~2 g (I = m c^2/3) + motor/prop ~3 g at ~3 cm from the axis.
p.I_joint = 2e-3*p.wing_chord^2/3 + 3e-3*0.03^2;   % [kg m^2] ~ 5.5e-6  [ASSUMED]
p.c_joint = 1e-5;                  % [N m s/rad] viscous joint friction       [ASSUMED]
% Quasi-static thrust -> sweep map of the elastic sweep joint [32]:
%   theta = theta- for T <= T_a, linear up to theta+ at T = T_b (thrust PER MOTOR).
% T_a ~ cruise thrust (flat-plate drag at 18 deg, see check_trim_forward).
p.T_sweep_a = 0.06;                % [N] [ASSUMED]
p.T_sweep_b = 0.30;                % [N] [ASSUMED]
p.N_elem    = 20;                  % blade elements per wing (discretisation)
end
