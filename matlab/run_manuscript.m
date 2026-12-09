%% RUN_MANUSCRIPT  Reproduce the numerical checks and figures of the manuscript.
%  Toolbox-free. Run this file from the matlab/ folder. Units: mm, rad, s.
%  Outputs: printed checks plus PNG figures in matlab/figs_matlab/.
%  Runtime: a few minutes, because the 3 x 3 control study runs by default
%  (set RUN_CONTROL = false in Section 9 to skip it).
%
%  The six files are
%     CR7Robot.m       data, frames, orientation
%     CR7Kinematics.m  FK, IK, Newton IK
%     CR7Differential.m Jacobian, singularities, statics
%     CR7Trajectory.m  joint and Cartesian trajectories
%     CR7Dynamics.m    rigid-body dynamics and joint control (Part 3)
%     run_manuscript.m this driver
%
%  Joint limits used here: q2 in [-66,+100] deg and q3 in [-244,+139] deg
%  (datasheet drawing); J1 and J4..J6 symmetric about the model zero.

clear; clc; close all;
d2r = pi/180; r2d = 180/pi;
P = CR7Robot.data();
figdir = fullfile(fileparts(mfilename('fullpath')), 'figs_matlab');
if ~exist(figdir, 'dir'), mkdir(figdir); end

fprintf('=== %s ===\n', P.name);
fprintf('payload %.0f kg, reach %d mm, mass %.0f kg, repeatability +/-%.2f mm\n', ...
        P.payload, P.reach, P.mass, P.repeat);
fprintf('link lengths [mm]: d1=%g a1=%g a2=%g a3=%g d4=%g d6=%g\n', ...
        P.d1, P.a1, P.a2, P.a3, P.d4, P.d6);
fprintf('reach from J1 axis a1+a2+sqrt(a3^2+d4^2) = %.2f mm\n\n', P.a1+P.a2+P.L3);

%% 1) Frames, positions and elementary operators
R_AB = CR7Robot.Rz(30*d2r)*CR7Robot.Ry(-10*d2r);
T_AB = CR7Robot.hom(R_AB, [220; 140; 110]);
pA = T_AB*[[100; 50; 30]; 1];
fprintf('point in {A} = [%.3f %.3f %.3f]\n', pA(1:3));

p = [300; 200; 400];
rho = hypot(p(1),p(2)); phi = atan2(p(2),p(1)); z = p(3);
r = norm(p); th = acos(p(3)/r);
p_cyl = [rho*cos(phi); rho*sin(phi); z];
p_sph = r*[sin(th)*cos(phi); sin(th)*sin(phi); cos(th)];
fprintf('cyl rho=%.3f phi=%.2f deg z=%.3f; sph r=%.3f theta=%.2f deg\n', ...
        rho, phi*r2d, z, r, th*r2d);
assert(norm(p_cyl-p) < 1e-9 && norm(p_sph-p) < 1e-9, 'cyl/sph round trip failed');

k = [0;0;1]; th = 30*d2r;
K = [0 -k(3) k(2); k(3) 0 -k(1); -k(2) k(1) 0];
assert(norm(eye(3)+sin(th)*K+(1-cos(th))*K^2 - CR7Robot.Rz(th)) < 1e-12, ...
       'Rodrigues does not match Rz');
T_ex = CR7Robot.hom(CR7Robot.Rz(30*d2r), [10;5;0]);
p_ex = T_ex*[[3;7;0];1];
fprintf('Craig example pA = [%.3f %.3f %.3f] (expect 9.098 12.562 0)\n', p_ex(1:3));
T_inv = [T_ex(1:3,1:3)', -T_ex(1:3,1:3)'*T_ex(1:3,4); 0 0 0 1];
assert(norm(T_inv*T_ex - eye(4)) < 1e-12, 'inverse failed');

figure(1); clf; hold on; grid on; axis equal; view(35,25);
CR7Robot.plotFrame(eye(4), 80, 'A'); CR7Robot.plotFrame(T_AB, 80, 'B');
plot3(pA(1),pA(2),pA(3),'ko','MarkerFaceColor','k');
text(pA(1),pA(2),pA(3),'  P');
xlabel('x [mm]'); ylabel('y [mm]'); zlabel('z [mm]');
title('Frames {A}, {B} and point P');
set(gcf,'Name','Frames');

%% 2) Orientation representations (sample pose of the manuscript)
q = [30 20 -40 10 50 -15]*d2r;
T06 = CR7Kinematics.fk(q); Rm = T06(1:3,1:3);
fprintf('\norientation: orth err = %.2e, det = %.6f\n', norm(Rm'*Rm-eye(3)), det(Rm));
[W,Pp,R] = CR7Robot.rot2wpr(Rm);
fprintf('W,P,R = %.2f %.2f %.2f deg (expect 172.53 -60.45 47.35)\n', W*r2d, Pp*r2d, R*r2d);
assert(norm(CR7Robot.Rz(R)*CR7Robot.Ry(Pp)*CR7Robot.Rx(W) - Rm) < 1e-12);
[a,b,g] = CR7Robot.rot2zyz(Rm);
fprintf('ZYZ = %.2f %.2f %.2f deg (expect 38.77 119.28 175.78)\n', a*r2d, b*r2d, g*r2d);
assert(norm(CR7Robot.Rz(a)*CR7Robot.Ry(b)*CR7Robot.Rz(g) - Rm) < 1e-12);
[kax, thax] = CR7Robot.rot2axang(Rm);
fprintf('axis = [%.4f %.4f %.4f], angle = %.2f deg (expect [-0.8121 -0.3198 -0.4882], 162.73)\n', ...
        kax, thax*r2d);
qt = CR7Robot.rot2quat(Rm);
fprintf('quat [w x y z] = %.4f %.4f %.4f %.4f (expect 0.1501 -0.8029 -0.3162 -0.4826)\n', qt);
assert(norm(CR7Robot.quat2rot(qt) - Rm) < 1e-12);

%% 3) Forward kinematics
disp('Standard DH  [theta_off  d  a  alpha(deg)]');
disp([P.dh_std(:,1)*r2d, P.dh_std(:,2:3), P.dh_std(:,4)*r2d]);
disp('Modified DH  [alpha_prev(deg)  a_prev  theta_off(deg)  d]');
disp([P.dh_mod(:,1)*r2d, P.dh_mod(:,2), P.dh_mod(:,3)*r2d, P.dh_mod(:,4)]);

T0 = CR7Kinematics.fk(zeros(1,6));
fprintf('\nq=0     : p = [%g %g %g] (expect 550 0 805)\n', T0(1:3,4));
Ts = CR7Kinematics.fk([0 90 -90 0 0 0]*d2r);
fprintf('stretch : p = [%g %g %g] (expect 990 0 365)\n', Ts(1:3,4));
[Tstd, Tf] = CR7Kinematics.fk(q, 'std');
Tmod = CR7Kinematics.fk(q, 'mod');
fprintf('sample  : p = [%.2f %.2f %.2f] (expect 559.46 335.29 880.88)\n', Tstd(1:3,4));
fprintf('max |std - mod| = %.2e\n', max(abs(Tstd(:)-Tmod(:))));

q23 = q(2)+q(3);
rho = P.a1 + P.a2*sin(q(2)) + P.a3*sin(q23) + P.d4*cos(q23);
zw  = P.d1 + P.a2*cos(q(2)) + P.a3*cos(q23) - P.d4*sin(q23);
pw  = [rho*cos(q(1)); rho*sin(q(1)); zw];
fprintf('wrist-centre closed-form error = %.2e mm\n', norm(pw - Tf(1:3,4,5)));
fprintf('flange position error (pw+d6*a) = %.2e mm\n', ...
        norm(pw + P.d6*Tstd(1:3,3) - Tstd(1:3,4)));
R06 = CR7Robot.Rz(q(1))*CR7Robot.Rx(-pi/2)*CR7Robot.Rz(q23-pi/2) ...
     *CR7Robot.Rx(-pi/2)*CR7Robot.Rz(q(4))*CR7Robot.Rx(pi/2) ...
     *CR7Robot.Rz(q(5))*CR7Robot.Rx(-pi/2)*CR7Robot.Rz(q(6));
fprintf('orientation closed-form error = %.2e\n', norm(R06 - Tstd(1:3,1:3)));

rng(1); worst = 0;
for n = 1:200
    qr = -2 + 4*rand(1,6);
    [A, Af] = CR7Kinematics.fk(qr,'std'); B = CR7Kinematics.fk(qr,'mod');
    q23 = qr(2)+qr(3);
    rr = P.a1+P.a2*sin(qr(2))+P.a3*sin(q23)+P.d4*cos(q23);
    zz = P.d1+P.a2*cos(qr(2))+P.a3*cos(q23)-P.d4*sin(q23);
    e = max([max(abs(A(:)-B(:))), ...
             norm([rr*cos(qr(1)); rr*sin(qr(1)); zz]-Af(1:3,4,5))]);
    worst = max(worst,e);
end
fprintf('worst deviation over 200 random poses = %.2e\n', worst);

figure(2); clf;
poses = {zeros(1,6), q};
titles = {'q = 0', 'q = [30 20 -40 10 50 -15] deg'};
for s = 1:2
    [~, F] = CR7Kinematics.fk(poses{s});
    subplot(1,2,s); hold on; grid on; axis equal; view(35,22);
    pts = squeeze(F(1:3,4,[1 2 3 4 5 7]))';
    plot3(pts(:,1),pts(:,2),pts(:,3),'-o','LineWidth',4, ...
          'Color',[0.18 0.55 0.34],'MarkerFaceColor','k');
    for i = 1:7, CR7Robot.plotFrame(F(:,:,i), 70, sprintf('{%d}', i-1)); end
    xlabel('x [mm]'); ylabel('y [mm]'); zlabel('z [mm]'); title(titles{s});
    xlim([-200 700]); ylim([-400 400]); zlim([0 900]);
end
set(gcf,'Name','CR-7iA/L frames');

%% 4) Inverse kinematics
fprintf('\nL3 = %.2f mm, delta = %.2f deg, reach from J1 = %.2f mm\n', ...
        P.L3, P.delta*r2d, P.a1+P.a2+P.L3);
q_true = [83.0 54.5 4.7 -65.1 -48.7 -67.2]*d2r;
Td = CR7Kinematics.fk(q_true);
[Q, lab, inlim] = CR7Kinematics.ik(Td);
fprintf('%d solutions for the manuscript pose\n', size(Q,1));
for i = 1:size(Q,1)
    err = max(max(abs(CR7Kinematics.fk(Q(i,:)) - Td)));
    fprintf('%s  %8.2f %8.2f %8.2f %8.2f %8.2f %8.2f   inlim=%d  FK err=%.1e\n', ...
            lab{i}, Q(i,:)*r2d, inlim(i), err);
end

R = Td(1:3,1:3); pw = Td(1:3,4) - P.d6*R(:,3);
SA = CR7Kinematics.ikArm(pw,'algebraic');
SG = CR7Kinematics.ikArm(pw,'geometric');
fprintf('max |algebraic - geometric| arm angles = %.2e rad\n', ...
        max(max(abs(SA(:,1:3)-SG(:,1:3)))));
R03 = CR7Robot.Rz(SA(1,1))*CR7Robot.Rx(-pi/2) ...
     *CR7Robot.Rz(SA(1,2)+SA(1,3)-pi/2)*CR7Robot.Rx(-pi/2);
WZ = CR7Kinematics.ikWrist(R03.'*R,'zyz');
WI = CR7Kinematics.ikWrist(R03.'*R,'invtrans');
Rb = @(w) CR7Robot.Rz(w(1))*CR7Robot.Rx(pi/2)*CR7Robot.Rz(w(2)) ...
          *CR7Robot.Rx(-pi/2)*CR7Robot.Rz(w(3));
for k = 1:2
    fprintf('wrist sol %d rebuild error: zyz %.1e, invtrans %.1e\n', k, ...
            norm(Rb(WZ(k,:))-R03.'*R), norm(Rb(WI(k,:))-R03.'*R));
end

rng(3); worst = 0; found = 0; N = 300;
for n = 1:N
    qr = (P.qmin + (P.qmax-P.qmin).*rand(1,6))*0.9;
    qr(5) = (0.15 + 1.75*rand)*sign(randn);
    T = CR7Kinematics.fk(qr); S = CR7Kinematics.ik(T);
    for i = 1:size(S,1)
        worst = max(worst, max(max(abs(CR7Kinematics.fk(S(i,:))-T))));
    end
    found = found + any(max(abs(CR7Robot.wrapPi(S - qr)),[],2) < 1e-8);
end
fprintf('round trip: worst FK error %.2e mm, original q found in %d/%d poses\n', ...
        worst, found, N);

qs = [30 20 -40 10 50 -15]*d2r;
[qn, it, e] = CR7Kinematics.ikNewton(CR7Kinematics.fk(qs), qs + 0.15);
fprintf('Newton: %d iterations, final error %.1e\n', it, e(end));

figure(3); clf;
for i = 1:size(Q,1)
    subplot(2,4,i); hold on; axis equal; grid on; view(35,20);
    [~, F] = CR7Kinematics.fk(Q(i,:));
    pts = squeeze(F(1:3,4,[1 2 3 4 5 7])).';
    col = [0.18 0.55 0.34]; if ~inlim(i), col = [0.6 0.6 0.6]; end
    plot3(pts(:,1),pts(:,2),pts(:,3),'-o','LineWidth',3, ...
          'Color',col,'MarkerFaceColor','k');
    CR7Robot.plotFrame(F(:,:,7), 60); title(lab{i});
    xlim([-500 800]); ylim([-600 600]); zlim([0 1100]);
end
set(gcf,'Name','Eight IK solutions');

%% 5) Differential kinematics, singularities and statics
J = CR7Differential.jacobian(q);
fprintf('\ndet J = %.4e (expect -5.88e7)\n', det(J));
h = 1e-6; Jn = zeros(6); T0 = CR7Kinematics.fk(q);
for i = 1:6
    dq = zeros(1,6); dq(i) = h; T1 = CR7Kinematics.fk(q+dq);
    S = (T1(1:3,1:3)-T0(1:3,1:3))*T0(1:3,1:3).';
    Jn(:,i) = [(T1(1:3,4)-T0(1:3,4))/h; [S(3,2); S(1,3); S(2,1)]/h];
end
fprintf('max |J - J_numeric| = %.2e\n', max(abs(J(:)-Jn(:))));
Jt = CR7Differential.jacobian(q,'tool');
fprintf('tool-frame Jacobian norm = %.3f\n', norm(Jt));

[Ja, E, phi] = CR7Differential.analytic(q);
fprintf('W,P,R = %.2f %.2f %.2f deg; cos(P) = %.3f = det(Eo) = %.3f\n', ...
        phi*r2d, cos(phi(2)), det(E(4:6,4:6)));
fprintf('|J - E*Ja| = %.2e\n', max(max(abs(J - E*Ja))));

vd = [100; 0; 0; 0; 0; 0.1];
qd = J \ vd;
fprintf('joint rates [deg/s] = %s\n', mat2str(qd.'*r2d, 4));
lam = 0.05; Jdls = J.'/(J*J.' + lam^2*eye(6));
fprintf('DLS rates [deg/s]   = %s\n', mat2str((Jdls*vd).'*r2d, 4));

tests = {'sample', q;
         'zero', zeros(1,6);
         'stretched', [0 85 -P.delta*r2d 0 50 0]*d2r;
         'shoulder',  [0 0 -92.04 0 50 0]*d2r};
for k = 1:size(tests,1)
    qq = tests{k,2};
    [w, parts, type] = CR7Differential.singularity(qq);
    fprintf('%-10s |detJ| numeric = %.3e, closed form = %.3e, type = %s\n', ...
            tests{k,1}, abs(det(CR7Differential.jacobian(qq))), w, strjoin(type,','));
end
rng(1); mx = 0;
for n = 1:200
    qr = -2 + 4*rand(1,6);
    mx = max(mx, abs(abs(det(CR7Differential.jacobian(qr))) ...
                     - CR7Differential.singularity(qr)));
end
fprintf('max |numeric - closed form| over 200 random q = %.2e\n', mx);

m = P.payload; g = 9.81; f = [0;0;+m*g]; rTool = [0;0;100];
tau = CR7Differential.staticTorque(q, f, rTool);
fprintf('static torques [N m] = %s (expect 0 -47.27 -36.94 1.55 -10.59 0)\n', ...
        mat2str(tau,4));
fprintf('wrist limits [N m] = %s; lever for 16.6 N m = %.3f m\n', ...
        mat2str(P.wrist_moment), 16.6/(m*g));

qsweep = (-60:2:95)*d2r; wv = zeros(size(qsweep));
for i = 1:numel(qsweep)
    wv(i) = abs(det(CR7Differential.jacobian([0 qsweep(i) -40*d2r 0 50*d2r 0])));
end
figure(4); clf;
plot(qsweep*r2d, wv); grid on;
xlabel('q_2 [deg]'); ylabel('|det J|');
title('Manipulability along a J2 sweep');
set(gcf,'Name','Manipulability');

%% 6) Trajectories
q0 = -30; qf = 45; T = 2; t = linspace(0, T, 801);
c  = CR7Trajectory.cubic(q0, qf, T);
a5 = CR7Trajectory.quintic(q0, qf, T);
[ql, vl, al, tb, acc] = CR7Trajectory.lspb(q0, qf, T, 60, t);
fprintf('\ncubic  peaks: v = %.2f, a = %.2f (expect 56.25, 112.5)\n', ...
        max(abs(CR7Trajectory.polyEval(c,t,1))), ...
        max(abs(CR7Trajectory.polyEval(c,t,2))));
fprintf('quintic peaks: v = %.2f, a = %.2f (expect 70.31, 108.25)\n', ...
        max(abs(CR7Trajectory.polyEval(a5,t,1))), ...
        max(abs(CR7Trajectory.polyEval(a5,t,2))));
fprintf('LSPB: tb = %.2f s, acc = %.1f deg/s^2 (expect 0.75, 80)\n', tb, acc);
vpl = P.v_plan*r2d; apl = P.a_plan*r2d;
Tm = arrayfun(@(D) CR7Trajectory.tmin(D, vpl, apl), [75 40 10]);
fprintf('Tmin for 75/40/10 deg = %.3f %.3f %.3f s (expect 1.083 0.733 0.365); sync T = %.3f s\n', ...
        Tm, max(Tm));

figure(5); clf;
for d = 0:2
    lsp = [ql; vl; al];
    subplot(3,1,d+1);
    plot(t, CR7Trajectory.polyEval(c,t,d), t, CR7Trajectory.polyEval(a5,t,d), ...
         t, lsp(d+1,:), '--'); grid on;
    yl = {'q [deg]','dq [deg/s]','ddq [deg/s^2]'}; ylabel(yl{d+1});
end
subplot(3,1,1); legend('cubic','quintic','LSPB'); xlabel('t [s]');
set(gcf,'Name','Point-to-point');

qw = [-30 10 60 45]; tw = [0 1 2.5 4]; tt = linspace(0, 4, 801);
v = CR7Trajectory.splineVel(qw, tw, 0, 0);
fprintf('\nspline velocities = %s (expect [0 55.26 3.68 0])\n', mat2str(v, 4));
y_sp = zeros(size(tt));
for i = 1:numel(tt)
    k = min(find(tw <= tt(i), 1, 'last'), 3);
    a = CR7Trajectory.cubic(qw(k), qw(k+1), tw(k+1)-tw(k), v(k), v(k+1));
    y_sp(i) = CR7Trajectory.polyEval(a, tt(i)-tw(k));
end
expAcc = [-18.95, -49.82];
for k = 2:3
    a1 = CR7Trajectory.cubic(qw(k-1), qw(k), tw(k)-tw(k-1), v(k-1), v(k));
    a2 = CR7Trajectory.cubic(qw(k), qw(k+1), tw(k+1)-tw(k), v(k), v(k+1));
    accL = CR7Trajectory.polyEval(a1, tw(k)-tw(k-1), 2);
    accR = CR7Trajectory.polyEval(a2, 0, 2);
    fprintf('acceleration at t=%.1f: left %.2f | right %.2f (expect %.2f, C2)\n', ...
            tw(k), accL, accR, expAcc(k-1));
    assert(abs(accL-accR) < 1e-9, 'spline acceleration is not continuous');
end
C = CR7Trajectory.traj434(qw, diff(tw));
fprintf('4-3-4 join velocity = %.2f deg/s (expect 71.75)\n', ...
        CR7Trajectory.polyEval(C{1}, tw(2)-tw(1), 1));
yb = CR7Trajectory.blend(qw, tw, [0 .4 .4 0], tt);
fprintf('blend passes q(1.0) = %.2f, q(2.5) = %.2f (expect 9.67, 57.83)\n', ...
        CR7Trajectory.blend(qw,tw,[0 .4 .4 0],1.0), ...
        CR7Trajectory.blend(qw,tw,[0 .4 .4 0],2.5));

figure(6); clf;
plot(tt, y_sp, tt, yb, '--'); hold on; plot(tw, qw, 'ko'); grid on;
legend('cubic spline','parabolic blends');
xlabel('t [s]'); ylabel('q [deg]'); title('Waypoint trajectories');
set(gcf,'Name','Waypoints');

%% 7) Operational-space trajectory: straight line + SLERP, IK to joints
qA = [-20 25 -55 10 60 -30]*d2r; qB = [25 35 -75 -15 70 40]*d2r;
TA = CR7Kinematics.fk(qA); TB = CR7Kinematics.fk(qB);
Ttot = 2; N = 201; ts = linspace(0, Ttot, N);
s = 10*(ts/Ttot).^3 - 15*(ts/Ttot).^4 + 6*(ts/Ttot).^5;
L = norm(TB(1:3,4)-TA(1:3,4));
fprintf('\nline length = %.1f mm, peak speed = %.0f mm/s (expect 476.9, 447)\n', ...
        L, 1.875*L/Ttot);
Rrel = TA(1:3,1:3).'*TB(1:3,1:3);
[k, th] = CR7Robot.rot2axang(Rrel);
fprintf('relative rotation: %.2f deg about [%.3f %.3f %.3f] (expect 41.20, [0.412 -0.004 0.911])\n', ...
        th*r2d, k);
qa = CR7Robot.rot2quat(TA(1:3,1:3)); qb = CR7Robot.rot2quat(TB(1:3,1:3));
Q = zeros(N,6); prev = qA; perr = 0;
for i = 1:N
    Tt = eye(4);
    Tt(1:3,4) = TA(1:3,4) + s(i)*(TB(1:3,4)-TA(1:3,4));
    Tt(1:3,1:3) = CR7Robot.quat2rot(CR7Trajectory.slerp(qa, qb, s(i)));
    S = CR7Kinematics.ik(Tt, prev(4));
    [~, j] = min(max(abs(CR7Robot.wrapPi(S - prev)), [], 2));
    prev = S(j,:); Q(i,:) = prev;
    Tchk = CR7Kinematics.fk(prev);
    perr = max(perr, norm(Tchk(1:3,4) - Tt(1:3,4)));
end
qd = zeros(size(Q));
for i = 1:6
    qd(:,i) = gradient(Q(:,i), ts);
end
fprintf('IK along line: max position error %.1e mm, inside limits = %d\n', ...
        perr, all(all(Q >= P.qmin & Q <= P.qmax)));
fprintf('max joint speed [deg/s] = %s\n', mat2str(max(abs(qd))*r2d, 3));

figure(7); clf;
subplot(1,2,1); plot(ts, Q*r2d); grid on;
xlabel('t [s]'); ylabel('deg'); legend('q1','q2','q3','q4','q5','q6');
subplot(1,2,2); hold on; grid on; axis equal; view(35,20);
for sv = [1 101 201]
    [~, F] = CR7Kinematics.fk(Q(sv,:));
    pts = squeeze(F(1:3,4,[1 2 3 4 5 7])).';
    plot3(pts(:,1),pts(:,2),pts(:,3),'-o','LineWidth',2);
end
xlabel('x [mm]'); ylabel('y [mm]'); zlabel('z [mm]');
title('Cartesian line at three samples');
set(gcf,'Name','Cartesian trajectory');

%% 8) Dynamics (Part 3, Section 10)
Ld  = CR7Dynamics.params();                                      % robot + vacuum plate
Ldp = CR7Dynamics.params(struct('gripper', false, 'payload', 7)); % rated 7 kg payload (tool included)
fprintf('\nlink  mass[kg]   COM_i [mm]                 Ixx      Iyy      Izz\n');
for i = 1:6
    fprintf('%d   %8.3f   %8.2f %8.2f %8.2f   %.4g  %.4g  %.4g   posdef=%d\n', ...
            i, Ld(i).m, Ld(i).c*1000, Ld(i).I(1,1), Ld(i).I(2,2), Ld(i).I(3,3), ...
            all(eig(Ld(i).I) > 0));
    fprintf('    I = %s\n', mat2str(Ld(i).I, 4));
end
fprintf('moving mass = %.3f kg (expect 42.879); base 12.530 kg -> total 55.409 kg\n', ...
        sum([Ld.m]));

[M, g] = CR7Dynamics.MG(q, Ld);
[~, gp] = CR7Dynamics.MG(q, Ldp);
fprintf('M =\n%s\n', mat2str(M, 4));
fprintf('eig(M) = %s\n', mat2str(eig(M).', 4));
fprintf('g (robot+plate)  = %s (expect [0 -55.30 -24.69 0.07 -0.48 0])\n', mat2str(g.', 4));
fprintf('g (7 kg payload) = %s (expect [0 -100.09 -59.76 1.57 -10.74 0])\n', mat2str(gp.', 4));
Lq = CR7Dynamics.params(struct('gripper', false, 'payload', 7, 'mass_scale', 0));
[~, g_pay] = CR7Dynamics.MG(q, Lq);
fprintf('payload-only g  = %s (expect [0 -47.27 -36.94 1.55 -10.59 0])\n', ...
        mat2str(g_pay.', 4));

rng(2); e1 = 0; e2 = 0; e3 = 0;
for n = 1:50
    qr = -1.5 + 3*rand(1,6);
    qdr = -2 + 4*rand(6,1);
    qddr = -5 + 10*rand(6,1);
    tEL = CR7Dynamics.inverse(qr, qdr, qddr, Ld);
    tNE = CR7Dynamics.rne(qr, qdr, qddr, Ld);
    e1 = max(e1, max(abs(tEL - tNE)));
    [Mr, ~] = CR7Dynamics.MG(qr, Ld);
    e2 = max(e2, max(max(abs(Mr - Mr.'))));
    [Cr, dM] = CR7Dynamics.coriolis(qr, qdr, Ld);
    Md = zeros(6);
    for k = 1:6, Md = Md + dM{k}*qdr(k); end
    Nn = Md - 2*Cr;
    e3 = max(e3, max(max(abs(Nn + Nn.'))));
end
fprintf('EL vs NE max error = %.2e N m (expect ~1e-8)\n', e1);
fprintf('M symmetry = %.2e ; |Mdot-2C skew| = %.2e\n', e2, e3);
h = 1e-6; gn = zeros(6,1);
for k = 1:6
    e = zeros(1,6); e(k) = h;
    gn(k) = (CR7Dynamics.potential(q+e, Ld) - CR7Dynamics.potential(q-e, Ld))/(2*h);
end
fprintf('g vs dP/dq error = %.2e\n', max(abs(gn - g)));

Tid = 2; tsd = linspace(0, Tid, 201);
tau = zeros(numel(tsd),6); tau0 = tau; gg = tau; Ad = zeros(6,6);
for i = 1:6, Ad(i,:) = CR7Trajectory.quintic(qA(i), qB(i), Tid); end
for k = 1:numel(tsd)
    qk = zeros(1,6); qdk = zeros(6,1); qddk = zeros(6,1);
    for i = 1:6
        qk(i)   = CR7Trajectory.polyEval(Ad(i,:), tsd(k));
        qdk(i)  = CR7Trajectory.polyEval(Ad(i,:), tsd(k), 1);
        qddk(i) = CR7Trajectory.polyEval(Ad(i,:), tsd(k), 2);
    end
    tau(k,:)  = CR7Dynamics.inverse(qk, qdk, qddk, Ldp).';
    tau0(k,:) = CR7Dynamics.inverse(qk, qdk, qddk, Ld).';
    [~, gk] = CR7Dynamics.MG(qk, Ldp); gg(k,:) = gk.';
end
fprintf('peak |tau| robot + plate  = %s (expect 3.80 70.60 22.06 0.14 0.48 0)\n', ...
        mat2str(max(abs(tau0)), 4));
fprintf('peak |tau| 7 kg payload   = %s (expect 7.55 116.63 54.74 3.05 10.77 0)\n', ...
        mat2str(max(abs(tau)), 4));
fprintf('peak |gravity| + payload  = %s (expect 0 115.89 54.74 2.33 10.85 0)\n', ...
        mat2str(max(abs(gg)), 4));

figure(8); clf;
subplot(1,2,1); plot(tsd, tau); grid on;
xlabel('t [s]'); ylabel('N m'); title('Inverse dynamics (7 kg payload)');
legend('\tau_1','\tau_2','\tau_3','\tau_4','\tau_5','\tau_6');
subplot(1,2,2); plot(tsd, gg); grid on;
xlabel('t [s]'); title('Gravity part g(q)');
set(gcf,'Name','Inverse dynamics');

[ttd, Xd] = CR7Dynamics.forward(q, zeros(1,6), [], [0 1], Ld);
E0 = CR7Dynamics.energy(Xd(1,1:6), Xd(1,7:12), Ld);
E1 = CR7Dynamics.energy(Xd(end,1:6), Xd(end,7:12), Ld);
pk = max(abs(Xd(:,7:12)));
[mx, jm] = max(pk);
fprintf('free motion: dE = %.2e J, peak |qdot| = %.2f rad/s at J%d\n', E1 - E0, mx, jm);
fprintf('  per-joint peak |qdot| [rad/s] = %s\n', mat2str(pk, 4));
fprintf('  (J6 inertia %.2e kg m^2; no motor inertia or damping in the model)\n', Ld(6).I(3,3));
assert(abs(E1 - E0) < 1e-6, 'energy is not conserved in the free motion');

figure(9); clf;
plot(ttd, Xd(:,1:6)*r2d); grid on;
xlabel('t [s]'); ylabel('deg'); title('Free motion under gravity (no actuator torque)');
set(gcf,'Name','Free motion');

%% 9) Control (Part 3): gains, one controller step, and the full 3 x 3 study
prm = CR7Dynamics.gains(Ldp, qA, 30, 1, 1e-3);
fprintf('\ncontrol: diag M(qA) = %s\n', ...
        mat2str(diag(CR7Dynamics.MG(qA, Ldp)).', 4));
fprintf('Kp = %s\n', mat2str(prm.Kp.', 4));
[qr1, qdr1, qddr1] = CR7Dynamics.ctrlRef(1, qA, qB, 2);
tauPID = CR7Dynamics.ctrlPID(qA(:), zeros(6,1), qr1, qdr1, qddr1, zeros(6,1), prm);
tauCT  = CR7Dynamics.ctrlComputedTorque(qA(:), zeros(6,1), qr1, qdr1, qddr1, zeros(6,1), prm);
fprintf('controller step at t=1 s: |tau_PID| = %.2f N m, |tau_CT| = %.2f N m\n', ...
        norm(tauPID), norm(tauCT));

RUN_CONTROL = true;    % full 3 x 3 study (1 kHz, 3 s); takes a few minutes
if RUN_CONTROL
    CR7Dynamics.demoControl(true, figdir);
end

%% 10) Save the figures
names = {'fig1_frames','fig2_robot_poses','fig3_ik8','fig4_manipulability', ...
         'fig5_p2p','fig6_waypoints','fig7_cartesian','fig8_inverse_dynamics', ...
         'fig9_free_motion'};
for k = 1:numel(names)
    if ~ishandle(k)
        warning('run_manuscript:missingFigure', ...
                'Figure %d (%s) is not available - skipped.', k, names{k});
        continue
    end
    set(k, 'PaperPositionMode', 'auto');
    print(k, '-dpng', '-r150', fullfile(figdir, [names{k} '.png']));
    print(k, '-dpdf', fullfile(figdir, [names{k} '.pdf']));
end
fprintf('\nSaved 9 driver figures and 4 control figures to %s\n', figdir);
fprintf('Set RUN_CONTROL = false in this file to skip the control study.\n');

%% 11) Optional Robotics Toolbox cross-check
CR7Differential.crosscheck();
