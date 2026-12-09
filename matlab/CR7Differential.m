classdef CR7Differential
%CR7DIFFERENTIAL  Jacobians, singularities and statics of the CR-7iA/L.
%
%   J          = CR7Differential.jacobian(q)       6x6 geometric Jacobian [v;w]
%   [Ja,E,phi] = CR7Differential.analytic(q)       analytic Jacobian for W-P-R
%   [w,parts,type] = CR7Differential.singularity(q) closed-form |det J|
%   tau        = CR7Differential.staticTorque(q,f,r) joint torques for a flange force
%   ok         = CR7Differential.crosscheck()      optional toolbox cross-check
%
%   Lengths in mm, angles in rad, forces in N, torques in N*m.
%
%   See also CR7Robot, CR7Kinematics, run_manuscript.

    methods (Static)

        function J = jacobian(q, frame)
            %JACOBIAN  6x6 geometric Jacobian [v; w] of the flange.
            %   frame: 'base' (default) or 'tool'.
            if nargin < 2, frame = 'base'; end
            [~, Tf] = CR7Kinematics.fk(q, 'std');
            pe = Tf(1:3,4,7); J = zeros(6,6);
            for i = 1:6
                z = Tf(1:3,3,i); o = Tf(1:3,4,i);
                J(1:3,i) = cross(z, pe - o);  J(4:6,i) = z;
            end
            if strcmpi(frame,'tool')
                R = Tf(1:3,1:3,7).'; J = blkdiag(R, R)*J;
            end
        end

        function [Ja, E, phi] = analytic(q)
            %ANALYTIC  Analytic Jacobian for FANUC W-P-R angles, Rz(R)*Ry(P)*Rx(W).
            %   J = E*Ja with E = blkdiag(I, Eo).  Singular when cos(P) = 0.
            J = CR7Differential.jacobian(q);
            T = CR7Kinematics.fk(q);
            [W, Pp, R] = CR7Robot.rot2wpr(T(1:3,1:3)); phi = [W Pp R];
            Eo = [cos(R)*cos(Pp), -sin(R), 0;
                  sin(R)*cos(Pp),  cos(R), 0;
                 -sin(Pp),         0,      1];          % omega = Eo*[dW;dP;dR]
            E = blkdiag(eye(3), Eo);
            Ja = E \ J;
        end

        function [w, parts, type] = singularity(q)
            %SINGULARITY  |det J| from rho_w*a2*L3*|sin(q3+delta)|*|sin(q5)|.
            P = CR7Robot.data();
            [~, Tf] = CR7Kinematics.fk(q); pw = Tf(1:3,4,5);
            rho = hypot(pw(1), pw(2));
            parts = struct('rho_w', rho, ...
                           'sin_elbow', sin(q(3)+P.delta), ...
                           'sin_q5', sin(q(5)));
            w = rho*P.a2*P.L3*abs(parts.sin_elbow)*abs(parts.sin_q5);
            tol = 1e-6; type = {};
            if abs(parts.sin_elbow) < tol, type{end+1} = 'elbow'; end
            if rho < 1e-3,                 type{end+1} = 'shoulder'; end
            if abs(parts.sin_q5) < tol,    type{end+1} = 'wrist'; end
            if isempty(type), type = {'regular'}; end
        end

        function tau = staticTorque(q, f, rTool)
            %STATICTORQUE  Joint torques [N*m] for the flange to EXERT force f.
            %   f     : 3x1 force in the base frame [N].
            %   rTool : 3x1 point in the flange frame [mm] relative to the flange origin.
            %   To hold a payload of weight W: f = [0;0;+W].
            T = CR7Kinematics.fk(q); R = T(1:3,1:3);
            mu = cross(R*(rTool(:)/1000), f(:));   % N*m about the flange origin
            J = CR7Differential.jacobian(q); J(1:3,:) = J(1:3,:)/1000;
            tau = (J.'*[f(:); mu]).';
        end

        function ok = crosscheck()
            %CROSSCHECK  Optional independent check with a robotics toolbox.
            %   Compares forward kinematics, the geometric Jacobian, the mass
            %   matrix, gravity torques and inverse dynamics with MATLAB's
            %   Robotics System Toolbox (importrobot/rigidBodyTree, using a
            %   temporary URDF built from the same parameters) and with Peter
            %   Corke's Robotics Toolbox (SerialLink) when it is on the path.
            %   Returns false when no supported toolbox is available.
            ok = false;
            q = [30 20 -40 10 50 -15]*pi/180;

            % ---- Peter Corke Robotics Toolbox (SerialLink) ----
            if ~isempty(which('SerialLink')) && ~isempty(which('Revolute'))
                fprintf('--- Peter Corke Robotics Toolbox (SerialLink) ---\n');
                try
                    P = CR7Robot.data();
                    Lr(1) = Revolute('d', P.d1, 'a', P.a1, 'alpha', -pi/2);
                    Lr(2) = Revolute('d', 0,    'a', P.a2, 'alpha', 0,     'offset', -pi/2);
                    Lr(3) = Revolute('d', 0,    'a', P.a3, 'alpha', -pi/2);
                    Lr(4) = Revolute('d', P.d4, 'a', 0,    'alpha', pi/2);
                    Lr(5) = Revolute('d', 0,    'a', 0,    'alpha', -pi/2);
                    Lr(6) = Revolute('d', P.d6, 'a', 0,    'alpha', 0);
                    robot = SerialLink(Lr, 'name', 'CR7iAL');
                    Tr = robot.fkine(q);
                    try, Tr = double(Tr); catch, Tr = Tr.T; end
                    fprintf('FK   : max |ours - RTB| = %.1e\n', ...
                            max(max(abs(CR7Kinematics.fk(q) - Tr))));
                    Jr = robot.jacob0(q);
                    fprintf('J    : max |ours - RTB| = %.1e\n', ...
                            max(max(abs(CR7Differential.jacobian(q) - Jr))));
                    t = linspace(0, 2, 201); qt = jtraj(zeros(1,6), q, t);
                    a5 = CR7Trajectory.quintic(0, 1, 2);
                    s = CR7Trajectory.polyEval(a5, t);
                    fprintf('jtraj: max |ours - RTB| = %.1e (rest-to-rest quintic)\n', ...
                            max(max(abs(qt - s(:)*q))));
                    ok = true;
                catch err
                    warning('CR7Differential:corke', ...
                            'Corke Robotics Toolbox check failed: %s', err.message);
                end
            end

            % ---- MATLAB Robotics System Toolbox (rigidBodyTree) ----
            if isempty(which('importrobot')) || isempty(which('rigidBodyTree'))
                if ~ok
                    disp('No supported Robotics Toolbox on the path - cross-check skipped.');
                end
                return
            end
            L = CR7Dynamics.params();
            urdf = CR7Differential.writeURDF(L);
            cleanup = onCleanup(@() CR7Differential.cleanupFile(urdf)); %#ok<NASGU>
            fprintf('--- MATLAB Robotics System Toolbox (rigidBodyTree) ---\n');
            try
                robot = importrobot(urdf);
            catch err
                warning('CR7Differential:noRTB', ...
                        'Robotics System Toolbox not usable: %s', err.message);
                return
            end
            robot.DataFormat = 'row';
            robot.Gravity = [0 0 -9.81];

            try
                T = getTransform(robot, q, 'link6');
                T06 = CR7Kinematics.fk(q);
                fprintf('FK   : max |ours - RTB| = %.1e mm, %.1e (rotation)\n', ...
                        max(abs(T06(1:3,4) - 1000*T(1:3,4))), ...
                        max(max(abs(T06(1:3,1:3) - T(1:3,1:3)))));

                Jr = geometricJacobian(robot, q, 'link6');  % [omega; v], v in m/s
                J  = CR7Differential.jacobian(q);           % [v; omega], v in mm/s
                Jc = [J(4:6,:); J(1:3,:)/1000];             % [omega; v], v in m/s
                fprintf('J    : max |ours - RTB| = %.1e\n', max(max(abs(Jc - Jr))));

                Mr = massMatrix(robot, q);
                gr = gravityTorque(robot, q);
                [M, g] = CR7Dynamics.MG(q, L);
                fprintf('M    : max |ours - RTB| = %.1e (relative %.1e)\n', ...
                        max(max(abs(M - Mr))), ...
                        max(max(abs(M - Mr)))/max(max(abs(Mr))));
                fprintf('g    : max |ours - RTB| = %.1e N m\n', max(abs(g(:) - gr(:))));

                e = 0;
                for k = 1:20
                    qr   = 0.8*sin(0.7*k*(1:6));
                    qdr  = 0.5*cos(0.3*k*(1:6));
                    qddr = 0.4*sin(0.5*k*(1:6) + 1);
                    e = max(e, max(abs(CR7Dynamics.rne(qr, qdr.', qddr.', L) ...
                                     - inverseDynamics(robot, qr, qdr, qddr).')));
                end
                fprintf('ID   : max |ours - RTB| = %.1e N m over 20 states\n', e);
                ok = true;
            catch err
                warning('CR7Differential:noRTB', ...
                        'Robotics System Toolbox check failed: %s', err.message);
            end
        end

        function ok = checkurdf(file)
            %CHECKURDF  Compare the ROS URDF with the dynamic model.
            %   ok = CR7Differential.checkurdf(file) imports file with the
            %   Robotics System Toolbox and compares forward kinematics, the mass
            %   matrix, the gravity vector and inverse dynamics with CR7Dynamics.
            %   The default file is ../urdf/cr7ial.urdf. Returns false when the
            %   toolbox is not available.
            ok = false;
            if nargin < 1
                file = fullfile(fileparts(mfilename('fullpath')), '..', 'urdf', 'cr7ial.urdf');
            end
            if isempty(which('importrobot')) || isempty(which('rigidBodyTree'))
                disp('Robotics System Toolbox not available - URDF check skipped.');
                return
            end
            robot = importrobot(file);
            robot.DataFormat = 'row';
            robot.Gravity = [0 0 -9.81];
            q = [30 20 -40 10 50 -15]*pi/180;
            L = CR7Dynamics.params();
            fprintf('--- URDF check: %s ---\n', file);
            T = getTransform(robot, q, 'tool0', 'base_link');
            T0 = CR7Kinematics.fk(q);
            fprintf('FK   : max |ours - URDF| = %.1e mm, %.1e (rotation)\n', ...
                    max(abs(T0(1:3,4) - 1000*T(1:3,4))), ...
                    max(max(abs(T0(1:3,1:3) - T(1:3,1:3)))));
            M = massMatrix(robot, q);
            [Md, gd] = CR7Dynamics.MG(q, L);
            gr = gravityTorque(robot, q);
            fprintf('M    : max |ours - URDF| = %.1e (relative %.1e)\n', ...
                    max(max(abs(Md - M))), max(max(abs(Md - M)))/max(max(abs(Md))));
            fprintf('g    : max |ours - URDF| = %.1e N m\n', max(abs(gd(:) - gr(:))));
            e = 0;
            for k = 1:20
                qr   = 0.8*sin(0.7*k*(1:6));
                qdr  = 0.5*cos(0.3*k*(1:6));
                qddr = 0.4*sin(0.5*k*(1:6) + 1);
                e = max(e, max(abs(CR7Dynamics.rne(qr, qdr.', qddr.', L) ...
                                 - inverseDynamics(robot, qr, qdr, qddr).')));
            end
            fprintf('ID   : max |ours - URDF| = %.1e N m over 20 states\n', e);
            ok = true;
        end

    end

    methods (Static, Access = private)

        function f = writeURDF(L)
            %WRITEURDF  Temporary URDF built from the dynamic parameters L.
            %   Each link is a revolute joint about z (carrying the DH theta
            %   offset) followed by a fixed joint with the DH transform
            %   Tz(d) Tx(a) Rx(alpha); the body then carries the DH-frame
            %   mass properties, so the tree is exactly the model of
            %   CR7Dynamics. The caller deletes the file.
            P = CR7Robot.data();
            f = [tempname '.urdf'];
            fid = fopen(f, 'w');
            if fid < 0
                error('CR7Differential:urdf', 'Cannot write %s', f);
            end
            fprintf(fid, '<?xml version="1.0"?>\n<robot name="CR7iAL">\n');
            fprintf(fid, '  <link name="base"/>\n');
            for i = 1:6
                r = P.dh_std(i,:);                 % [theta_off d a alpha]
                if i == 1
                    parent = 'base';
                else
                    parent = sprintf('link%d', i-1);
                end
                fprintf(fid, '  <link name="rot%d"/>\n', i);
                fprintf(fid, ['  <joint name="j%d" type="revolute">' ...
                    '<parent link="%s"/><child link="rot%d"/>' ...
                    '<origin xyz="0 0 0" rpy="0 0 %.17g"/>' ...
                    '<axis xyz="0 0 1"/>' ...
                    '<limit lower="-6.2832" upper="6.2832" effort="1000" velocity="10"/>' ...
                    '</joint>\n'], i, parent, i, r(1));
                I = L(i).I;
                fprintf(fid, ['  <link name="link%d"><inertial>' ...
                    '<origin xyz="%.17g %.17g %.17g" rpy="0 0 0"/>' ...
                    '<mass value="%.17g"/>' ...
                    '<inertia ixx="%.17g" ixy="%.17g" ixz="%.17g" iyy="%.17g" iyz="%.17g" izz="%.17g"/>' ...
                    '</inertial></link>\n'], i, L(i).c(1), L(i).c(2), L(i).c(3), ...
                    L(i).m, I(1,1), I(1,2), I(1,3), I(2,2), I(2,3), I(3,3));
                fprintf(fid, ['  <joint name="f%d" type="fixed">' ...
                    '<parent link="rot%d"/><child link="link%d"/>' ...
                    '<origin xyz="%.17g 0 %.17g" rpy="%.17g 0 0"/>' ...
                    '</joint>\n'], i, i, i, r(3)/1000, r(2)/1000, r(4));
            end
            fprintf(fid, '</robot>\n');
            fclose(fid);
        end

        function cleanupFile(f)
            %CLEANUPFILE  Delete the temporary URDF, ignoring file locks.
            if exist(f, 'file') == 2
                try
                    delete(f);
                catch
                    % leave the temporary file for the OS to clean up
                end
            end
        end

    end
end
