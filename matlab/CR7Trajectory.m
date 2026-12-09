classdef CR7Trajectory
%CR7TRAJECTORY  Joint-space, waypoint and orientation trajectories.
%
%   a          = CR7Trajectory.cubic(q0,qf,T)         cubic coefficients
%   a          = CR7Trajectory.quintic(q0,qf,T)       quintic coefficients
%   y          = CR7Trajectory.polyEval(a,t,d)        polynomial / derivative
%   [q,v,a]    = CR7Trajectory.lspb(q0,qf,T,vc,t)     trapezoidal velocity
%   T          = CR7Trajectory.tmin(D,vmax,amax)      minimum move time
%   v          = CR7Trajectory.splineVel(q,t,v0,vn)   C2 spline waypoint rates
%   C          = CR7Trajectory.traj434(q,T)           4-3-4 polynomial segments
%   y          = CR7Trajectory.blend(q,t,dt,tt)       linear + parabolic blends
%   q          = CR7Trajectory.slerp(q0,q1,s)         quaternion SLERP
%
%   Times in s, angles in rad, polynomial coefficients ascending.
%
%   See also CR7Robot, CR7Kinematics, run_manuscript.

    methods (Static)

        function a = cubic(q0, qf, T, v0, vf)
            %CUBIC  [a0 a1 a2 a3] with q(0)=q0, q(T)=qf, dq(0)=v0, dq(T)=vf.
            if nargin < 4, v0 = 0; end
            if nargin < 5, vf = 0; end
            D = qf - q0;
            a = [q0, v0, ...
                 (3*D-(2*v0+vf)*T)/T^2, ...
                 (-2*D+(v0+vf)*T)/T^3];
        end

        function a = quintic(q0, qf, T, v0, vf, al0, alf)
            %QUINTIC  [a0..a5] with position, velocity and acceleration at both ends.
            if nargin < 4, v0 = 0; end
            if nargin < 5, vf = 0; end
            if nargin < 6, al0 = 0; end
            if nargin < 7, alf = 0; end
            D = qf - q0;
            a = [q0, v0, al0/2, ...
                (20*D-(8*vf+12*v0)*T-(3*al0-alf)*T^2)/(2*T^3), ...
                (-30*D+(14*vf+16*v0)*T+(3*al0-2*alf)*T^2)/(2*T^4), ...
                (12*D-6*(vf+v0)*T-(al0-alf)*T^2)/(2*T^5)];
        end

        function y = polyEval(a, t, d)
            %POLYEVAL  Evaluate sum a(k+1)*t^k or its d-th derivative.
            if nargin < 3, d = 0; end
            y = zeros(size(t));
            for k = d:numel(a)-1
                f = 1;
                for m = 0:d-1, f = f*(k-m); end
                y = y + a(k+1)*f*t.^(k-d);
            end
        end

        function [q, v, a, tb, acc] = lspb(q0, qf, T, vc, t)
            %LSPB  Trapezoidal velocity profile (linear segment with parabolic blends).
            %   Requires |D|/T < |vc| <= 2|D|/T.
            D = abs(qf - q0); s = sign(qf - q0); vc = abs(vc);
            assert(vc > D/T - 1e-12 && vc <= 2*D/T + 1e-12, ...
                   'vc must satisfy D/T < vc <= 2D/T');
            tb = (-D + vc*T)/vc;  acc = vc^2/(-D + vc*T);
            q = zeros(size(t)); v = q; a = q;
            for i = 1:numel(t)
                ti = t(i);
                if ti < tb
                    q(i) = 0.5*acc*ti^2;          v(i) = acc*ti;     a(i) = acc;
                elseif ti <= T - tb
                    q(i) = vc*(ti - tb/2);        v(i) = vc;         a(i) = 0;
                else
                    q(i) = D - 0.5*acc*(T-ti)^2;  v(i) = acc*(T-ti); a(i) = -acc;
                end
            end
            q = q0 + s*q; v = s*v; a = s*a;
        end

        function T = tmin(D, vmax, amax)
            %TMIN  Minimum rest-to-rest time for displacement D.
            D = abs(D);
            if D*amax >= vmax^2
                T = D/vmax + vmax/amax;      % trapezoidal
            else
                T = 2*sqrt(D/amax);          % triangular
            end
        end

        function v = splineVel(q, t, v0, vn)
            %SPLINEVEL  Waypoint velocities of the C2 cubic spline.
            n = numel(q); h = diff(t(:)).'; A = zeros(n-2); b = zeros(n-2,1);
            for k = 1:n-2
                A(k,k) = 2*(h(k)+h(k+1));
                if k > 1,   A(k,k-1) = h(k+1); end
                if k < n-2, A(k,k+1) = h(k);   end
                b(k) = 3/(h(k)*h(k+1))*(h(k)^2*(q(k+2)-q(k+1)) ...
                                      + h(k+1)^2*(q(k+1)-q(k)));
            end
            b(1) = b(1) - h(2)*v0;  b(end) = b(end) - h(n-2)*vn;
            v = [v0; A\b; vn].';
        end

        function C = traj434(q, T)
            %TRAJ434  4-3-4 polynomial through 4 waypoints; T = [T1 T2 T3].
            %   C{1} quartic, C{2} cubic, C{3} quartic (ascending coefficients).
            A = zeros(14); b = zeros(14,1);
            A(1,:)  = CR7Trajectory.trajRow(0,4,0,0);      b(1)  = q(1);
            A(2,:)  = CR7Trajectory.trajRow(0,4,T(1),0);   b(2)  = q(2);
            A(3,:)  = CR7Trajectory.trajRow(5,3,0,0);      b(3)  = q(2);
            A(4,:)  = CR7Trajectory.trajRow(5,3,T(2),0);   b(4)  = q(3);
            A(5,:)  = CR7Trajectory.trajRow(9,4,0,0);      b(5)  = q(3);
            A(6,:)  = CR7Trajectory.trajRow(9,4,T(3),0);   b(6)  = q(4);
            A(7,:)  = CR7Trajectory.trajRow(0,4,0,1);
            A(8,:)  = CR7Trajectory.trajRow(0,4,0,2);
            A(9,:)  = CR7Trajectory.trajRow(9,4,T(3),1);
            A(10,:) = CR7Trajectory.trajRow(9,4,T(3),2);
            A(11,:) = CR7Trajectory.trajRow(0,4,T(1),1) - CR7Trajectory.trajRow(5,3,0,1);
            A(12,:) = CR7Trajectory.trajRow(0,4,T(1),2) - CR7Trajectory.trajRow(5,3,0,2);
            A(13,:) = CR7Trajectory.trajRow(5,3,T(2),1) - CR7Trajectory.trajRow(9,4,0,1);
            A(14,:) = CR7Trajectory.trajRow(5,3,T(2),2) - CR7Trajectory.trajRow(9,4,0,2);
            c = A\b;
            C = {c(1:5).', c(6:9).', c(10:14).'};
        end

        function v = trajRow(c0, ord, t, d)
            %TRAJROW  Row of the 4-3-4 system for one segment derivative. Internal helper.
            v = zeros(1,14);
            for k = d:ord
                f = 1;
                for m = 0:d-1, f = f*(k-m); end
                v(c0+k+1) = f*t^(k-d);
            end
        end

        function y = blend(q, t, dt, tt)
            %BLEND  Linear segments with parabolic blends of duration dt(k).
            n = numel(q); v = diff(q(:)).'./diff(t(:)).'; y = zeros(size(tt));
            for i = 1:numel(tt)
                x = tt(i); done = false;
                for k = 2:n-1
                    t0 = t(k) - dt(k)/2; t1 = t(k) + dt(k)/2;
                    if x >= t0 && x <= t1
                        ac = (v(k)-v(k-1))/dt(k); tau = x - t0;
                        y(i) = q(k) - v(k-1)*dt(k)/2 + v(k-1)*tau + 0.5*ac*tau^2;
                        done = true; break;
                    end
                end
                if ~done
                    k = max(min(find(t <= x, 1, 'last'), n-1), 1);
                    y(i) = q(k) + v(k)*(x - t(k));
                end
            end
        end

        function q = slerp(q0, q1, s)
            %SLERP  Spherical linear interpolation between unit quaternions [w x y z].
            c = dot(q0, q1);
            if c < 0, q1 = -q1; c = -c; end
            if c > 0.9999
                q = (1-s)*q0 + s*q1; q = q/norm(q);
            else
                W = acos(c);
                q = (sin((1-s)*W)*q0 + sin(s*W)*q1)/sin(W);
            end
        end

    end
end
