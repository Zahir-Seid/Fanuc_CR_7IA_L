function out = CR7PcbDemo(bin, doPlot, videoFile)
%CR7PCBDEMO  Play the PCB inspection and sorting motion on CR7iAL_Assembly.
%   out = CR7PcbDemo() runs the ACCEPT cycle; use 'REJECT' or 'REVIEW' for
%   the other bins. out = CR7PcbDemo(bin, false) skips the plots, and
%   out = CR7PcbDemo(bin, true, 'file.mp4') also records the Mechanics
%   Explorer animation with smwritevideo (needs the viewer tab, i.e. a
%   desktop MATLAB session).
%
%   The Simscape model runs in closed loop with
%       tau = tau_ff(t) + Kp.*(q_ref - q) + Kd.*(qd_ref - qd)
%   where tau_ff is the inverse-dynamics torque along the reference
%   (computed once with CR7Dynamics.rne) and Kp, Kd come from
%   CR7Dynamics.gains at the first pose (wn = 30 rad/s, zeta = 1).
%
%   out.t, out.q, out.qref   logged and reference angles [rad]
%   out.e                    tracking error [rad]
%   out.maxErrDeg            per-joint max |error| [deg]
%   out.rmsErrDeg            per-joint RMS error [deg]
%   out.maxCartMm            max Cartesian error of the flange [mm]
%
%   See also CR7PcbTrajectory, CR7Dynamics, CR7Kinematics, CR7SmimportCheck.

if nargin < 1 || isempty(bin), bin = 'ACCEPT'; end
if nargin < 2, doPlot = true; end
mdl = 'CR7iAL_Assembly';
dt  = 1e-3;
s   = [-1 1 1 -1 1 -1];                 % q_sim = s .* q_pkg

R = CR7PcbTrajectory(dt, bin);
L = CR7Dynamics.params();

% feedforward torque along the reference, then mapped to the q_sim convention
tau = zeros(size(R.q));
for k = 1:size(R.q,1)
    tau(k,:) = CR7Dynamics.rne(R.q(k,:), R.qd(k,:).', R.qdd(k,:).', L).';
end
prm = CR7Dynamics.gains(L, R.q(1,:), 30, 1, dt);

load_system(mdl);
ws = get_param(mdl, 'ModelWorkspace');
ws.assignin('q_ref',  timeseries(R.q.*s,  R.t));
ws.assignin('qd_ref', timeseries(R.qd.*s, R.t));
ws.assignin('tau_ff', timeseries(tau.*s,  R.t));
ws.assignin('Kp',     prm.Kp(:).');
ws.assignin('Kd',     prm.Kd(:).');
ws.assignin('taumax', [120 160 120 30 20 10]);

out.simOut = sim(mdl, 'StopTime', num2str(R.T));
% q_log/qd_log are the joint sensors in SI units (rad, rad/s). The Simscape
% log (simlog) reports the joint display unit, so it is not used here.
ql = out.simOut.q_log; qdl = out.simOut.qd_log;
tt = ql.Time; q = ql.Data; qd = qdl.Data;
qref  = interp1(R.t, R.q.*s,  tt, 'linear', 'extrap');
qdref = interp1(R.t, R.qd.*s, tt, 'linear', 'extrap');
e = qref - q;

out.t = tt; out.q = q; out.qd = qd; out.qref = qref; out.e = e;
out.maxErrDeg = max(abs(e))*180/pi;
out.rmsErrDeg = sqrt(mean(e.^2))*180/pi;
ec = zeros(numel(tt),1);
for k = 1:numel(tt)
    T1 = CR7Kinematics.fk(q(k,:).*s);
    T2 = CR7Kinematics.fk(qref(k,:).*s);
    ec(k) = norm(T1(1:3,4) - T2(1:3,4));
end
out.cartErrMm = ec;
out.maxCartMm = max(ec);
out.ref = R;

fprintf('--- PCB demo: %s bin ---\n', upper(bin));
fprintf('duration  : %.2f s (%d samples)\n', R.T, numel(R.t));
fprintf('joint err : max %.4f deg, rms %.4f deg\n', max(out.maxErrDeg), max(out.rmsErrDeg));
fprintf('            per joint max [%s] deg\n', num2str(out.maxErrDeg, '%.4f '));
fprintf('cartesian : max %.3f mm\n', out.maxCartMm);

if doPlot
    figure('Name', ['PCB demo ' upper(bin)], 'Color', 'w');
    subplot(2,1,1);
    plot(tt, e*180/pi, 'LineWidth', 0.8); grid on;
    ylabel('joint error [deg]'); xlabel('t [s]');
    legend(compose('J%d', 1:6), 'Location', 'eastoutside');
    title(sprintf('Tracking error, %s bin (max %.4f deg)', upper(bin), max(out.maxErrDeg)));
    subplot(2,1,2);
    plot(tt, ec, 'k', 'LineWidth', 0.8); grid on;
    ylabel('flange error [mm]'); xlabel('t [s]');
    title(sprintf('Cartesian tracking error (max %.3f mm)', out.maxCartMm));
end

if nargin >= 3 && ~isempty(videoFile)
    try
        smwritevideo(mdl, videoFile, 'PlaybackSpeedRatio', 1, ...
            'FrameRate', 30, 'VideoFormat', 'mpeg-4', 'FrameSize', 'auto');
        fprintf('video     : %s\n', videoFile);
    catch e
        warning('CR7PcbDemo:video', 'Video not written: %s', e.message);
    end
end
end
