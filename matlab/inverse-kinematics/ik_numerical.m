function [q, err] = ik_numerical(T_target, q0)
%IK_NUMERICAL Numerical inverse kinematics for the FANUC CR-7iA/L.
%   [q, err] = IK_NUMERICAL(T_target, q0) finds joint angles (radians) whose
%   forward kinematics matches the target 4x4 transform. Q0 is the initial
%   guess (6-vector). ERR is the final weighted pose error.
%
%   Uses fminsearch; no Robotics System Toolbox required.

    if nargin < 2 || isempty(q0)
        q0 = zeros(1, 6);
    end

    % Soft joint limits (radians).
    qmin = [-2.97 -2.09 -2.09 -3.14 -2.09 -3.14];
    qmax = [ 2.97  2.09  2.09  3.14  2.09  3.14];

    % Position and orientation weights.
    wpos = 1.0;
    wori = 0.5;   % metres-equivalent weight for orientation error

    function e = cost(qv)
        T = fk(qv);
        dp = T_target(1:3,4) - T(1:3,4);
        % Rotation error via the trace of the relative rotation.
        dR = T_target(1:3,1:3)' * T(1:3,1:3);
        ang = acos(max(-1, min(1, (trace(dR) - 1) / 2)));
        pen = sum(max(0, qmin - qv).^2) + sum(max(0, qv - qmax).^2);
        e = wpos * (dp' * dp) + wori * ang^2 + 1e2 * pen;
    end

    opts = optimset('Display', 'off', 'MaxFunEvals', 2e4, 'MaxIter', 2e4);
    q = fminsearch(@cost, q0, opts);
    err = cost(q);
end
