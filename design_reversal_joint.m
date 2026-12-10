function d = design_reversal_joint(p, theta_design)
%% =========================================================
%  design_reversal_joint.m  -  Design of the wing reversal joint  (Sec. III-C)
%
%  REPLICATION of the paper's procedure: given theta-, psi, beta_w, find the
%  joint axis j, angle gamma and parameter c by solving
%     Eq. (3):  j = y_lg + y_l + c (y_lg x y_l)      with  y_lg = y_r
%     Eq. (4):  beta_w = 1/2 acos(-z_r' z_lg),       z_lg = Rj(gamma) z_l
%
%  Note on the text: the paper writes "y_lg + y_l = -y_r + y_l", but with Eq. (1)
%  it is y_r + y_l that is parallel to yb (Fig. 5) -> sign typo; we use y_lg = y_r.
%
%  Logic: for every c, j(c) is an axis that maps y_l onto y_r (j.y_l = j.y_r);
%  gamma(c) is the signed angle of that rotation; solve beta_w(c) = 19 deg.
% =========================================================
if nargin < 2, theta_design = p.theta_minus; end   % in revolving mode theta = theta- (Sec. III-C)

[Rr, Rl] = wing_frames(theta_design, p.psi);
yr = Rr(:,2); zr = Rr(:,3);
yl = Rl(:,2); zl = Rl(:,3);

    function [beta, g, j] = beta_of_c(c)
        j = yr + yl + c*cross(yr, yl);  j = j / norm(j);
        a = yl - (j'*yl)*j;  b = yr - (j'*yr)*j;          % projections normal to j
        g = atan2(j' * cross(a, b), a' * b);              % signed angle about j
        zlg  = rot_axis(j, g) * zl;
        beta = 0.5 * acos(max(-1, min(1, -zr' * zlg)));   % Eq. (4)
    end

% Branch c > 0: CLOCKWISE rotation (gamma < 0), the one chosen by the authors for bistability.
c = fzero(@(c) beta_of_c(c) - p.beta_w, [1e-3, 5]);
[beta, g, j] = beta_of_c(c);

d.c         = c;
d.j         = j;
d.gamma     = g;                 % [rad] clockwise (CW)
d.gamma_ccw = g + 2*pi;          % [rad] same rotation, counter-clockwise (CCW)
d.beta_w    = beta;
d.theta_design = theta_design;
d.R_r   = Rr;
d.R_l   = Rl;
d.R_lg  = rot_axis(j, g) * Rl;   % Eq. (2): R_lg = Rj(gamma) Rl(theta)

% Revolving axis.
% The paper (Sec. III-C, Fig. 5) states it is y_lg x y_l. That vector is normal to
% the span but does NOT make the pitch symmetric: about it the wings are pitched
% 27.7 deg (right) and 10.3 deg (left), because Eq. (4) only fixes the RELATIVE
% angle between the two normals (mean = 19 deg). The true two-fold symmetry axis
% is the bisector of z_r and -z_lg (both normal to y_r): about it both wings have
% pitch beta_w = 19 deg. We use it, and keep the paper's axis for comparison.
n_paper = cross(d.R_lg(:,2), yl);
d.n_rev_paper = sign(n_paper(3)) * n_paper / norm(n_paper);
n = zr - d.R_lg(:,3);
d.n_rev = sign(n(3)) * n / norm(n);
d.pitch_r_paper = acos(abs(zr' * d.n_rev_paper));          % 27.7 deg
d.pitch_l_paper = acos(abs(d.R_lg(:,3)' * d.n_rev_paper)); % 10.3 deg
d.axis_error    = acos(d.n_rev' * d.n_rev_paper);          % angle between the two axes
% Bistability threshold: zero of j.x_l(theta)  (see joint_torque_normalized)
d.theta_crit = atan2(j(1), j(2)*cos(p.psi/2) + j(3)*sin(p.psi/2));
end
