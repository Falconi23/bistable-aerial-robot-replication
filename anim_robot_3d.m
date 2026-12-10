function anim_robot_3d(p, d, outdir)
%% =========================================================
%  anim_robot_3d.m  -  3-D video of the robot and its two transformations
%
%  KINEMATIC animation built on the replicated geometry: wing frames of Eq. (1),
%  joint axis j and angle gamma solved from Eq. (3)-(4) (design_reversal_joint),
%  revolving axis = two-fold symmetry axis n_rev, torque curve tau_hat(theta) of
%  joint_torque_normalized. Attitudes, path and timing between key events are
%  ILLUSTRATIVE (scripted, not simulated); the event times follow the paper
%  (Sec. IV, V-D, V-E) and our simulations. Slow-motion phases are labelled.
%
%  Output: <outdir>/robot_transformation_3d.mp4  (1280x720, 30 fps, ~13 s)
% =========================================================
fps = 30;  T_end = 26;  speed = 2;              % script time runs 2x faster than video time
tv = 0:speed/fps:T_end;                          % -> ~13 s video

% ---------- geometry in the body frame (joint/CoM at the origin) ----------
c   = p.wing_chord;  r0 = p.wing_root;  sp = p.wing_span;
xcL = 0.25*c;  xcT = -0.75*c;                      % leading / trailing edge from the CoP line
r_prop = r0 + sp/2;  R_prop = 0.033;               % propeller at mid-span [Sec. III-A], ~65 mm disc
wingpts = @(R, s) [s*R(:,2)*r0 + R(:,1)*xcL, s*R(:,2)*(r0+sp) + R(:,1)*xcL, ...
                   s*R(:,2)*(r0+sp) + R(:,1)*xcT, s*R(:,2)*r0 + R(:,1)*xcT];
tailR  = Ry(p.beta_t);                             % negative (nose-down) incidence of the stabiliser
tailP  = [-p.l_t;0;0] + tailR*[ c*0 + [0.25 0.25 -0.75 -0.75]*p.tail_chord; ...
                                  [-1 1 1 -1]*p.tail_span/2; zeros(1,4)];
bodyP  = box3([0.045 -0.045], [-0.016 0.016], [-0.006 0.006]);
boomP  = [0.0 -p.l_t; 0 0; 0 0];

j = d.j;  g_flip = d.gamma;  th_m = p.theta_minus;  th_p = p.theta_plus;  th_c = d.theta_crit;

% spin direction in revolving mode: sign of the propeller yaw torque about n_rev
[Rr0, Rl0] = wing_frames(th_m, p.psi);  Rlg = rot_axis(j, g_flip)*Rl0;
tq = cross(-Rr0(:,2)*r_prop, Rr0(:,1)) + cross(Rlg(:,2)*r_prop, Rlg(:,1));
spin_sgn = sign(d.n_rev' * tq);
k = cross(d.n_rev, [0;0;1]);  R_align = rot_axis(k, acos(d.n_rev(3)));   % n_rev -> world z

% ---------- scripted timeline (video time) ----------
% phase table: t_start, title, explanation, playback
PH = {0,  'Forward flight',            'Wings rest at the back-swept stop (\theta = \theta^-): \tau > 0 holds the joint', 'accelerated \times2';
      3,  'Thrust up: wings sweep forward', 'Sweep \theta grows with thrust; the joint torque changes sign at \theta^*', 'slow motion \times0.5';
      6.4,'Wing reversal',            'Joint released: the left wing flips about j by \gamma and stops on the other stopper', 'slow motion \times0.5';
      8.6,'Revolving (hover) mode',   'Propellers now point in opposite directions: the robot spins about n_{rev}', 'slow motion \times0.5';
      14, 'Motors off',               'Drag of the pitched wings stops the rotation; lift drops and the robot falls', 'slow motion \times0.5';
      18, 'Nose down, wing flips back','Tail drag pitches the nose down; inflow on the left wing reverses the joint torque', 'slow motion \times0.5';
      20.5,'Forward flight again',     'Heading after the transition is not controlled (the robot was spinning)', 'accelerated \times2'};
key = @(t, tk, vk) interp1(tk, vk, min(max(t, tk(1)), tk(end)), 'pchip');

theta_t = @(t) key(t, [0 3 6.4 7.6 26], [th_m th_m th_p th_m th_m]);
phi_t   = @(t) key(t, [0 6.4 8.2 18.6 19.8 26], [0 0 g_flip g_flip 0 0]);
on_t    = @(t) double(t < 14 | t > 20.5);                          % motors on/off
thr_t   = @(t) on_t(t) .* key(t, [0 3 6.4 7 26], [0.5 0.5 1 0.6 0.6]);
% spin rate (visual rad/s, = 0.25 x 16 rad/s while revolving)
w_t     = @(t) key(t, [0 8.4 10 14 17.3 26], [0 0 4 4 0 0]);
spin = cumtrapz(tv, w_t(tv)) * spin_sgn;

% attitude keyframes (interpolated on SO(3))
R_fwd  = Ry(-deg2rad(18));                % 18 deg angle of attack [Sec. V-B]
R_up   = Ry(-deg2rad(45));
R_ndn  = Ry(deg2rad(65));
% world path (illustrative): x, y, z keyframes
tp = [0 3 6.4 8.6 10 13.5 14 18 20.5 23 26];
P  = [0 6 7.4 7.8 7.9 7.9 7.9 7.9 7.9 7.9 7.9;
      0 0 0   0.1 0.15 0.15 0.15 0.15 0.15 0.15 0.15;
      2 2 2.5 1.3 1.3 7.5 7.5 6.2 3.6 2.9 2.8];
psi_end = spin(find(tv >= 17.3, 1));
hd = Rz(psi_end) * R_align' * [1;0;0];  hd(3) = 0;  hd = hd/norm(hd);   % heading after recovery
P(1:2, end-1) = P(1:2, end-2) + 4*hd(1:2);
P(1:2, end)   = P(1:2, end-2) + 9*hd(1:2);
pos = [key(tv, tp, P(1,:)); key(tv, tp, P(2,:)); key(tv, tp, P(3,:))];

% ---------- figure ----------
f  = fig_light([40 40 1280 720]);
set(f, 'Resize', 'off', 'Visible', 'off');
cR = [0.851 0.325 0.098]; cL = [0 0.447 0.741]; cT = [0.929 0.694 0.125];

ax = axes(f, 'Position', [0.01 0.06 0.60 0.80]); hold(ax, 'on'); axis(ax, 'equal'); axis(ax, 'off');
view(ax, -38, 30); camproj(ax, 'perspective');
L = 0.22; set(ax, 'XLim', [-L L], 'YLim', [-L L], 'ZLim', [-L L], 'Clipping', 'off'); camzoom(ax, 1.25);
hWr = patch(ax, nan, nan, nan, cR, 'EdgeColor', 'k', 'LineWidth', 0.8);
hWl = patch(ax, nan, nan, nan, cL, 'EdgeColor', 'k', 'LineWidth', 0.8);
hTl = patch(ax, nan, nan, nan, cT, 'EdgeColor', 'k', 'LineWidth', 0.8);
hBd = patch(ax, 'Faces', bodyP.F, 'Vertices', nan(8,3), 'FaceColor', [0.95 0.95 0.95], 'EdgeColor', 'k');
hBm = plot3(ax, nan, nan, nan, 'k-', 'LineWidth', 2);
hJ  = plot3(ax, nan, nan, nan, '--', 'Color', [0.2 0.2 0.2], 'LineWidth', 1.5);
hJt = text(ax, 0, 0, 0, 'j', 'FontSize', 13, 'FontWeight', 'bold', 'FontAngle', 'italic');
hPd = gobjects(2,1); hPb = gobjects(2,1); hTh = gobjects(2,1);
for s = 1:2
    hPd(s) = patch(ax, nan, nan, nan, [0.6 0.6 0.6], 'FaceAlpha', 0.25, 'EdgeColor', 'none');
    hPb(s) = plot3(ax, nan, nan, nan, 'k-', 'LineWidth', 2.5);
    hTh(s) = quiver3(ax, 0, 0, 0, 0, 0, 0, 0, 'Color', [0.1 0.6 0.2], 'LineWidth', 2.2, 'MaxHeadSize', 0.6);
end
hSp = plot3(ax, nan, nan, nan, ':', 'Color', [0.4 0.4 0.4], 'LineWidth', 1.2);     % spin axis

% world trajectory panel
aw = axes(f, 'Position', [0.66 0.53 0.32 0.36]); hold(aw, 'on'); grid(aw, 'on'); box(aw, 'on');
plot3(aw, pos(1,:), pos(2,:), pos(3,:), '-', 'Color', [0.8 0.8 0.8], 'LineWidth', 1);
hPath = plot3(aw, nan, nan, nan, 'k-', 'LineWidth', 1.6);
hDot  = plot3(aw, nan, nan, nan, 'o', 'MarkerFaceColor', cL, 'MarkerEdgeColor', 'k', 'MarkerSize', 7);
axis(aw, 'equal'); view(aw, -30, 20);
xlabel(aw, 'x (m)'); ylabel(aw, 'y (m)'); zlabel(aw, 'z (m)'); title(aw, 'Path (illustrative)', 'FontWeight', 'normal');
set(aw, 'FontSize', 9, 'ZLim', [0 8.5]);

% joint-torque panel
at = axes(f, 'Position', [0.69 0.10 0.29 0.31]); hold(at, 'on'); box(at, 'on'); grid(at, 'on');
thg = linspace(th_m, th_p, 200);  tg = joint_torque_normalized(thg, j, p.psi);
area(at, rad2deg(thg(thg <= th_c)), tg(thg <= th_c), 'FaceColor', [0.80 0.92 0.82], 'EdgeColor', 'none');
area(at, rad2deg(thg(thg >= th_c)), tg(thg >= th_c), 'FaceColor', [0.97 0.82 0.80], 'EdgeColor', 'none');
plot(at, rad2deg(thg), tg, 'k-', 'LineWidth', 1.6);
yline(at, 0, 'k:'); xline(at, rad2deg(th_c), '--', sprintf('\\theta^* = %.1f°', rad2deg(th_c)), ...
    'LabelVerticalAlignment', 'bottom', 'FontSize', 9);
hTd = plot(at, nan, nan, 'o', 'MarkerFaceColor', cL, 'MarkerEdgeColor', 'k', 'MarkerSize', 8);
xlabel(at, 'sweep \theta (°)'); ylabel(at, '\tau_{fwd} / (f_A l_{span})');
title(at, 'Joint torque: green = held, red = released', 'FontWeight', 'normal');
set(at, 'FontSize', 9, 'XLim', rad2deg([th_m th_p]));

% captions
hT1 = annotation(f, 'textbox', [0.02 0.90 0.62 0.08], 'String', '', 'FontSize', 20, 'FontWeight', 'bold', ...
    'EdgeColor', 'none', 'Color', [0.51 0.14 0.20]);
hT2 = annotation(f, 'textbox', [0.02 0.85 0.62 0.05], 'String', '', 'FontSize', 12, 'EdgeColor', 'none', 'Interpreter', 'tex');
hT3 = annotation(f, 'textbox', [0.02 0.01 0.64 0.05], 'String', '', 'FontSize', 9.5, 'EdgeColor', 'none', 'Color', [0.35 0.35 0.35]);
annotation(f, 'textbox', [0.66 0.93 0.33 0.05], 'String', 'Kinematic animation on the replicated geometry (Eq. 1-4)', ...
    'FontSize', 9, 'EdgeColor', 'none', 'Color', [0.35 0.35 0.35], 'HorizontalAlignment', 'right');

vw = VideoWriter(fullfile(outdir, 'robot_transformation_3d.mp4'), 'MPEG-4');
vw.FrameRate = fps; vw.Quality = 95; open(vw);
blade = 0;
for n = 1:numel(tv)
    t = tv(n);
    th = theta_t(t);  ph = phi_t(t);
    [Rr, Rl] = wing_frames(th, p.psi);
    Rj = rot_axis(j, ph);  Rlx = Rj * Rl;
    % body attitude in the world
    Rb = attitude(t, R_fwd, R_up, R_ndn, R_align, spin(n), psi_end);
    W  = @(X) Rb * X;                                   % close-up: body centred at the origin
    Vr = W(wingpts(Rr, -1));  Vl = W(wingpts(Rlx, +1));
    set(hWr, 'XData', Vr(1,:), 'YData', Vr(2,:), 'ZData', Vr(3,:));
    set(hWl, 'XData', Vl(1,:), 'YData', Vl(2,:), 'ZData', Vl(3,:));
    Vt = W(tailP);  set(hTl, 'XData', Vt(1,:), 'YData', Vt(2,:), 'ZData', Vt(3,:));
    set(hBd, 'Vertices', W(bodyP.V')');
    Vb = W(boomP);  set(hBm, 'XData', Vb(1,:), 'YData', Vb(2,:), 'ZData', Vb(3,:));
    Vj = W([-0.09*j 0.09*j]);  set(hJ, 'XData', Vj(1,:), 'YData', Vj(2,:), 'ZData', Vj(3,:));
    set(hJt, 'Position', Vj(:,2)' * 1.08);
    % propellers (disc + rotating blade + thrust arrow)
    blade = blade + 1.3 * on_t(t);
    frames = {Rr, -1; Rlx, +1};
    for s = 1:2
        R = frames{s,1};  ctr = frames{s,2}*R(:,2)*r_prop + R(:,1)*(xcL + 0.012);
        u = R(:,2); v = R(:,3); a = linspace(0, 2*pi, 30);
        disc = W(ctr + R_prop*(u*cos(a) + v*sin(a)));
        bl   = W(ctr + R_prop*[-(u*cos(blade) + v*sin(blade)), (u*cos(blade) + v*sin(blade))]);
        set(hPd(s), 'XData', disc(1,:), 'YData', disc(2,:), 'ZData', disc(3,:), 'Visible', onoff(on_t(t)));
        set(hPb(s), 'XData', bl(1,:), 'YData', bl(2,:), 'ZData', bl(3,:));
        c0 = W(ctr); dv = W(R(:,1)) * 0.10 * thr_t(t);
        set(hTh(s), 'XData', c0(1), 'YData', c0(2), 'ZData', c0(3), 'UData', dv(1), 'VData', dv(2), 'WData', dv(3), ...
            'Visible', onoff(on_t(t)));
    end
    rev = t > 8.2 && t < 18.6;
    sa = [0 0; 0 0; -0.18 0.18];  set(hSp, 'XData', sa(1,:), 'YData', sa(2,:), 'ZData', sa(3,:), 'Visible', onoff(rev));
    % panels
    set(hPath, 'XData', pos(1,1:n), 'YData', pos(2,1:n), 'ZData', pos(3,1:n));
    set(hDot, 'XData', pos(1,n), 'YData', pos(2,n), 'ZData', pos(3,n));
    set(hTd, 'XData', rad2deg(th), 'YData', joint_torque_normalized(th, j, p.psi));
    k = find([PH{:,1}] <= t, 1, 'last');
    set(hT1, 'String', PH{k,2});  set(hT2, 'String', PH{k,3});
    s3 = sprintf('t_{video} = %4.1f s   |   %s   |   \\theta = %+5.1f°   |   wing-reversal angle \\phi = %6.1f°', ...
                 t/speed, PH{k,4}, rad2deg(th), rad2deg(ph));
    if rev, s3 = [s3 '   |   spin shown at 8 of 16 rad/s']; end
    set(hT3, 'String', s3);
    drawnow;
    writeVideo(vw, print(f, '-RGBImage', '-r0'));
end
close(vw); close(f);
end

% ---------------- helpers ----------------
function Rb = attitude(t, R_fwd, R_up, R_ndn, R_align, spin, psi_end)
Rs = Rz(spin) * R_align;                          % revolving attitude, spinning about world z
Re = Rz(psi_end) * R_align;                       % attitude when the spin has stopped
He = Rz(psi_end) * R_align;                       % heading reference after the transition
yaw_end = atan2(He(2,1), He(1,1));
if t < 3,        Rb = R_fwd;
elseif t < 6.4,  Rb = slerpR(R_fwd, R_up, smooth((t-3)/3.4));
elseif t < 8.6,  Rb = slerpR(R_up, Rs, smooth((t-6.4)/2.2));
elseif t < 17.3, Rb = Rs;
elseif t < 19.5, Rb = slerpR(Re, Rz(yaw_end)*R_ndn, smooth((t-17.3)/2.2));
elseif t < 22,   Rb = slerpR(Rz(yaw_end)*R_ndn, Rz(yaw_end)*R_fwd, smooth((t-19.5)/2.5));
else,            Rb = Rz(yaw_end)*R_fwd;
end
end
function R = slerpR(R0, R1, s)
M = real(logm(R0' * R1));  R = R0 * expm(s * M);
end
function s = smooth(x), x = min(max(x,0),1); s = x.^2 .* (3 - 2*x); end
function R = Ry(a), R = [cos(a) 0 sin(a); 0 1 0; -sin(a) 0 cos(a)]; end
function R = Rz(a), R = [cos(a) -sin(a) 0; sin(a) cos(a) 0; 0 0 1]; end
function o = onoff(b), if b, o = 'on'; else, o = 'off'; end, end
function B = box3(xr, yr, zr)
[X, Y, Z] = ndgrid(xr, yr, zr);
B.V = [X(:) Y(:) Z(:)];
B.F = [1 2 4 3; 5 6 8 7; 1 2 6 5; 3 4 8 7; 1 3 7 5; 2 4 8 6];
end
