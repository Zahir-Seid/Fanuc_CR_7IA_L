classdef CR7Kinematics
%CR7KINEMATICS  Forward, inverse and numerical kinematics of the CR-7iA/L.
%
%   [T06,Tf] = CR7Kinematics.fk(q)          forward kinematics ('std' or 'mod')
%   S        = CR7Kinematics.ikArm(pw)       arm joints from the wrist centre
%   W        = CR7Kinematics.ikWrist(R36)    wrist joints from R03'*R06
%   [Q,lab,inlim] = CR7Kinematics.ik(T)      up to 8 closed-form solutions
%   [q,it,err]    = CR7Kinematics.ikNewton(Td,q0)
%
%   Conventions (model zero = upper arm vertical, forearm forward):
%   q in rad, lengths in mm, T a 4x4 homogeneous transform in the base frame.
%
%   See also CR7Robot, CR7Differential, run_manuscript.

    methods (Static)

        function [T06, Tf] = fk(q, conv)
            %FK  Forward kinematics. Tf(:,:,i+1) is frame {i} in the base frame.
            if nargin < 2, conv = 'std'; end
            P = CR7Robot.data();
            Tf = zeros(4,4,7); T = eye(4); Tf(:,:,1) = T;
            for i = 1:6
                if strcmp(conv,'std')
                    r = P.dh_std(i,:);                 % [theta_off d a alpha]
                    A = CR7Robot.dhStd(q(i)+r(1), r(2), r(3), r(4));
                else
                    r = P.dh_mod(i,:);                 % [alpha_prev a_prev theta_off d]
                    A = CR7Robot.dhMod(r(1), r(2), q(i)+r(3), r(4));
                end
                T = T*A; Tf(:,:,i+1) = T;
            end
            T06 = T;
        end

        function S = ikArm(pw, method)
            %IKARM  Arm joints (q1,q2,q3) from the wrist centre pw (3x1, mm).
            %   S rows: [q1 q2 q3 shoulder elbow]; shoulder +1 front / -1 back,
            %   elbow +1 up / -1 down.
            if nargin < 2, method = 'algebraic'; end
            P = CR7Robot.data(); L3 = P.L3; dl = P.delta;
            rho0 = hypot(pw(1), pw(2)); S = zeros(0,5);
            for sh = [1 -1]
                if sh > 0
                    q1 = atan2(pw(2), pw(1));
                else
                    q1 = atan2(-pw(2), -pw(1));
                end
                if rho0 < 1e-9, q1 = 0; end
                dr = sh*rho0 - P.a1; dz = pw(3) - P.d1;
                r2 = dr^2 + dz^2; r = sqrt(r2);
                for el = [1 -1]
                    switch lower(method)
                        case 'algebraic'
                            C = (r2 - P.a2^2 - L3^2)/(2*P.a2*L3);
                            if abs(C) > 1 + 1e-12, continue; end
                            xi = el*acos(max(-1,min(1,C)));  q3 = xi - dl;
                            k1 = P.a2 + L3*cos(xi);  k2 = L3*sin(xi);
                            q2 = atan2(k1*dr - k2*dz, k1*dz + k2*dr);
                        case 'geometric'
                            ce = (P.a2^2 + L3^2 - r2)/(2*P.a2*L3);   % law of cosines
                            if abs(ce) > 1 + 1e-12, continue; end
                            eta = acos(max(-1,min(1,ce)));
                            q3  = el*(pi - eta) - dl;
                            if r < 1e-12
                                ep = 0;
                            else
                                ep = acos(max(-1,min(1,(P.a2^2 + r2 - L3^2)/(2*P.a2*r))));
                            end
                            q2  = atan2(dr, dz) - el*ep;         % SW angle minus angle at S
                        otherwise
                            error('method must be ''algebraic'' or ''geometric''');
                    end
                    S(end+1,:) = [CR7Robot.wrapPi([q1 q2 q3]), sh, el]; %#ok<AGROW>
                end
            end
        end

        function W = ikWrist(R36, method, q4ref)
            %IKWRIST  Wrist joints from R36 = Rz(q4)*Ry(-q5)*Rz(q6).
            %   W rows: [q4 q5 q6 sigma], sigma = -1 (q5<=0, "N") or +1 ("F").
            if nargin < 2, method = 'zyz'; end
            if nargin < 3, q4ref = 0; end
            sb = hypot(R36(3,1), R36(3,2));
            if sb < 1e-9                                % wrist singularity
                if R36(3,3) > 0
                    q5 = 0;   q6 = atan2(R36(2,1), R36(1,1)) - q4ref;
                else
                    q5 = -pi; q6 = atan2(R36(2,1), R36(2,2));
                end
                W = [CR7Robot.wrapPi(q4ref), CR7Robot.wrapPi(q5), CR7Robot.wrapPi(q6), 0];
                return;
            end
            switch lower(method)
                case 'zyz'
                    al = atan2(R36(2,3), R36(1,3));
                    b  = atan2(sb, R36(3,3));
                    ga = atan2(R36(3,2), -R36(3,1));
                    W = [al, -b, ga, -1;  al+pi, b, ga+pi, +1];
                case 'invtrans'
                    W = zeros(2,4); k = 0;
                    for q4 = [atan2(R36(2,3), R36(1,3)), atan2(R36(2,3), R36(1,3)) + pi]
                        q5 = atan2(-(cos(q4)*R36(1,3) + sin(q4)*R36(2,3)), R36(3,3));
                        M  = CR7Robot.Rx(pi/2)*CR7Robot.Rz(-q5)*CR7Robot.Rx(-pi/2) ...
                             *CR7Robot.Rz(-q4)*R36;        % = Rz(q6)
                        q6 = atan2(M(2,1), M(1,1));
                        k = k + 1; W(k,:) = [q4 q5 q6 sign(q5)];
                    end
                otherwise
                    error('method must be ''zyz'' or ''invtrans''');
            end
            W(:,1:3) = CR7Robot.wrapPi(W(:,1:3));
        end

        function [Q, labels, inlim] = ik(T, q4ref, armMethod, wristMethod)
            %IK  Closed-form IK (kinematic decoupling), up to 8 solutions.
            %   T      : 4x4 desired flange pose (mm).
            %   q4ref  : value of q4 used at a wrist singularity.
            %   Q      : Nx6 solutions [rad].
            %   labels : 'FUN' = shoulder F/B, elbow U/D, wrist N/F.
            %   inlim  : logical, solution within P.qmin..P.qmax.
            if nargin < 2, q4ref = 0; end
            if nargin < 3, armMethod = 'algebraic'; end
            if nargin < 4, wristMethod = 'zyz'; end
            P = CR7Robot.data();
            R = T(1:3,1:3); p = T(1:3,4);
            pw = p - P.d6*R(:,3);                       % wrist centre
            arm = CR7Kinematics.ikArm(pw, armMethod);
            Q = zeros(0,6); labels = {};
            for i = 1:size(arm,1)
                q1 = arm(i,1); q2 = arm(i,2); q3 = arm(i,3);
                R03 = CR7Robot.Rz(q1)*CR7Robot.Rx(-pi/2) ...
                     *CR7Robot.Rz(q2+q3-pi/2)*CR7Robot.Rx(-pi/2);
                W = CR7Kinematics.ikWrist(R03.'*R, wristMethod, q4ref);
                for j = 1:size(W,1)
                    Q(end+1,:) = CR7Robot.wrapPi([q1 q2 q3 W(j,1:3)]); %#ok<AGROW>
                    sh = 'FB'; el = 'UD'; wr = 'NF';
                    labels{end+1} = [sh((arm(i,4)<0)+1), el((arm(i,5)<0)+1), ...
                                     wr((W(j,4)>0)+1)]; %#ok<AGROW>
                end
            end
            inlim = all(Q >= P.qmin - 1e-9 & Q <= P.qmax + 1e-9, 2);
        end

        function [q, it, err] = ikNewton(Td, q0, tol, maxit)
            %IKNEWTON  Newton-Raphson IK with the geometric Jacobian.
            if nargin < 3, tol = 1e-10; end
            if nargin < 4, maxit = 50; end
            q = q0(:).'; err = zeros(maxit+1,1);
            for it = 0:maxit
                T = CR7Kinematics.fk(q);
                e = [Td(1:3,4) - T(1:3,4);
                     CR7Kinematics.rotvec(Td(1:3,1:3)*T(1:3,1:3).')];
                err(it+1) = norm(e);
                if err(it+1) < tol, break; end
                q = q + (CR7Differential.jacobian(q) \ e).';
            end
            err = err(1:it+1);
        end

        function w = rotvec(R)
            %ROTVEC  Rotation vector (axis*angle) of a rotation matrix. Internal helper.
            th = acos(max(-1,min(1,(trace(R)-1)/2)));
            if th < 1e-9, w = zeros(3,1); return; end
            w = th/(2*sin(th))*[R(3,2)-R(2,3); R(1,3)-R(3,1); R(2,1)-R(1,2)];
        end

    end
end
