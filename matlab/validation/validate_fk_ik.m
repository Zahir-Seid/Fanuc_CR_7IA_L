function ok = validate_fk_ik()
%VALIDATE_FK_IK Round-trip FK -> IK validation for the CR-7iA/L.
%   ok = VALIDATE_FK_IK() returns true if all test cases pass within tolerance.

    addpath(fullfile(fileparts(mfilename('fullpath')), '..', 'transformations'));
    addpath(fullfile(fileparts(mfilename('fullpath')), '..', 'forward-kinematics'));
    addpath(fullfile(fileparts(mfilename('fullpath')), '..', 'inverse-kinematics'));

    cases = [ 0.0  0.0  0.0  0.0  0.0  0.0;
             -0.5  0.3  0.6  0.2  0.4 -0.3;
              0.8 -0.7  1.0 -0.5  0.9  0.6 ];

    pos_tol = 1e-3;   % 1 mm
    ori_tol = 1e-3;   % rad

    ok = true;
    fprintf('%-5s %-12s %-12s\n', 'case', 'pos_err(m)', 'ori_err(rad)');
    for i = 1:size(cases, 1)
        q_true = cases(i, :);
        T_true = fk(q_true);

        [q_est, ~] = ik_numerical(T_true, zeros(1, 6));
        T_est = fk(q_est);

        dp = norm(T_true(1:3,4) - T_est(1:3,4));
        dR = T_true(1:3,1:3)' * T_est(1:3,1:3);
        da = acos(max(-1, min(1, (trace(dR) - 1) / 2)));

        pass = (dp <= pos_tol) && (da <= ori_tol);
        ok = ok && pass;

        fprintf('%-5d %-12.6g %-12.6g %s\n', i, dp, da, mat2str(pass));
    end

    if ok
        fprintf('ALL CASES PASSED\n');
    else
        fprintf('SOME CASES FAILED\n');
    end
end
