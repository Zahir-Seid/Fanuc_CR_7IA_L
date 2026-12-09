classdef CR7Robot
%CR7ROBOT  FANUC CR-7iA/L data, frames and orientation conversions.
%
%   P = CR7Robot.data() returns the single parameter struct of the model.
%   Every other class and the driver take their numbers from there.
%
%   Geometry from the FANUC dimensional drawing (50, 420, 80, 440, 35, 330 mm).
%   Joint limits: J2 -66..+100 deg and J3 -244..+139 deg from the datasheet
%   drawing; J1, J4..J6 are taken symmetric about the model zero because the
%   sources publish total travel only.
%
%   Units: mm, rad, s.
%
%   See also CR7Kinematics, CR7Differential, CR7Trajectory, run_manuscript.

    methods (Static)

        function P = data()
            %DATA  Single source of truth for the CR-7iA/L model.
            d2r = pi/180;
            P.name    = 'FANUC CR-7iA/L';
            P.payload = 7;            % kg
            P.reach   = 911;          % mm
            P.mass    = 55;           % kg (no controller)
            P.repeat  = 0.01;         % mm (+/-), ISO 9283
            P.power_kW = 0.5;         % kW (datasheet)
            P.vcart_max = 1000;       % mm/s (datasheet)
            % --- link geometry [mm] ---
            P.d1 = 330; P.a1 = 50; P.a2 = 440; P.a3 = 35; P.d4 = 420; P.d6 = 80;
            P.base_height_above_mount = 127;   % frame {0} above mounting surface (J2 axis is 457 mm above it)
            % --- joint data ---
            P.travel_deg = [340 166 383 380 240 720];   % total travel per axis
            P.vmax_deg   = 500*ones(1,6);               % deg/s (datasheet)
            P.vmax       = P.vmax_deg*d2r;
            P.wrist_moment  = [16.6 16.6 9.4];          % N*m  (J4,J5,J6)
            P.wrist_inertia = [0.47 0.47 0.15];         % kg*m^2
            P.qmin = [-170 -66  -244 -190 -120 -360]*d2r;   % rad (datasheet drawing)
            P.qmax = [ 170 100   139  190  120  360]*d2r;
            % --- planning limits used in the examples (NOT manufacturer data) ---
            P.v_plan = 100*d2r;  P.a_plan = 300*d2r;    % rad/s, rad/s^2
            % --- standard DH: rows = [theta_offset d a alpha] ---
            P.dh_std = [ 0        P.d1  P.a1  -pi/2;
                        -pi/2     0     P.a2   0;
                         0        0     P.a3  -pi/2;
                         0        P.d4  0      pi/2;
                         0        0     0     -pi/2;
                         0        P.d6  0      0 ];
            % --- modified DH: rows = [alpha_{i-1} a_{i-1} theta_offset d_i] ---
            P.dh_mod = [ 0       0      0       P.d1;
                        -pi/2    P.a1  -pi/2    0;
                         0       P.a2   0       0;
                        -pi/2    P.a3   0       P.d4;
                         pi/2    0      0       0;
                        -pi/2    0      0       P.d6 ];
            % --- derived constants for IK ---
            P.L3    = hypot(P.a3, P.d4);   % effective forearm length
            P.delta = atan2(P.d4, P.a3);   % elbow offset angle
        end

        function R = Rx(t)
            %RX  Rotation about x by t [rad].
            c = cos(t); s = sin(t);
            R = [1 0 0; 0 c -s; 0 s c];
        end

        function R = Ry(t)
            %RY  Rotation about y by t [rad].
            c = cos(t); s = sin(t);
            R = [c 0 s; 0 1 0; -s 0 c];
        end

        function R = Rz(t)
            %RZ  Rotation about z by t [rad].
            c = cos(t); s = sin(t);
            R = [c -s 0; s c 0; 0 0 1];
        end

        function T = transl(p)
            %TRANSL  Pure translation as a 4x4 homogeneous transform.
            T = CR7Robot.hom(eye(3), p);
        end

        function T = hom(R, p)
            %HOM  Build a 4x4 transform from rotation R and position p.
            T = [R, p(:); 0 0 0 1];
        end

        function A = dhStd(theta, d, a, alpha)
            %DHSTD  Standard DH transform Rz(theta) Tz(d) Tx(a) Rx(alpha).
            ct = cos(theta); st = sin(theta);
            ca = cos(alpha); sa = sin(alpha);
            A = [ct, -st*ca,  st*sa, a*ct;
                 st,  ct*ca, -ct*sa, a*st;
                 0,   sa,     ca,    d;
                 0,   0,      0,     1];
        end

        function A = dhMod(alphaPrev, aPrev, theta, d)
            %DHMOD  Modified (Craig) DH transform Rx(alphaPrev) Tx(aPrev) Rz(theta) Tz(d).
            ct = cos(theta); st = sin(theta);
            ca = cos(alphaPrev); sa = sin(alphaPrev);
            A = [ct,     -st,     0,   aPrev;
                 st*ca,   ct*ca, -sa, -sa*d;
                 st*sa,   ct*sa,  ca,  ca*d;
                 0,       0,      0,   1];
        end

        function plotFrame(T, L, name)
            %PLOTFRAME  Draw a coordinate triad (x red, y green, z blue).
            if nargin < 2, L = 50; end
            if nargin < 3, name = ''; end
            o = T(1:3,4); cols = {'r','g','b'};
            hold on;
            for k = 1:3
                e = o + L*T(1:3,k);
                plot3([o(1) e(1)],[o(2) e(2)],[o(3) e(3)], cols{k}, 'LineWidth', 1.5);
            end
            if ~isempty(name), text(o(1),o(2),o(3),['  ' name]); end
        end

        function [W, Pp, R] = rot2wpr(Rm)
            %ROT2WPR  FANUC W-P-R (fixed X,Y,Z): Rm = Rz(R)*Ry(P)*Rx(W).
            Pp = atan2(-Rm(3,1), hypot(Rm(1,1), Rm(2,1)));
            if abs(cos(Pp)) < 1e-9                  % gimbal lock: set R = 0
                R = 0;
                if Pp > 0
                    W = atan2(Rm(1,2), Rm(2,2));
                else
                    W = -atan2(Rm(1,2), Rm(2,2));
                end
            else
                R = atan2(Rm(2,1)/cos(Pp), Rm(1,1)/cos(Pp));
                W = atan2(Rm(3,2)/cos(Pp), Rm(3,3)/cos(Pp));
            end
        end

        function [a, b, g] = rot2zyz(Rm)
            %ROT2ZYZ  Euler Z-Y-Z: Rm = Rz(a)*Ry(b)*Rz(g).
            b = atan2(hypot(Rm(3,1),Rm(3,2)), Rm(3,3));
            if abs(sin(b)) < 1e-9
                a = 0; g = atan2(-Rm(1,2), Rm(1,1));
            else
                a = atan2(Rm(2,3)/sin(b), Rm(1,3)/sin(b));
                g = atan2(Rm(3,2)/sin(b), -Rm(3,1)/sin(b));
            end
        end

        function [k, theta] = rot2axang(Rm)
            %ROT2AXANG  Unit axis and angle [rad] of a rotation matrix.
            theta = acos(max(-1,min(1,(trace(Rm)-1)/2)));
            if abs(sin(theta)) < 1e-9
                if theta < 1e-9
                    k = [1;0;0];
                else
                    [~,i] = max(diag(Rm)); B = (Rm+eye(3))/2; k = B(:,i)/sqrt(B(i,i));
                end
            else
                k = [Rm(3,2)-Rm(2,3); Rm(1,3)-Rm(3,1); Rm(2,1)-Rm(1,2)]/(2*sin(theta));
            end
        end

        function q = rot2quat(Rm)
            %ROT2QUAT  Unit quaternion [w x y z] from a rotation matrix.
            tr = trace(Rm);
            if tr > 0
                w = sqrt(1+tr)/2;
                x = (Rm(3,2)-Rm(2,3))/(4*w);
                y = (Rm(1,3)-Rm(3,1))/(4*w);
                z = (Rm(2,1)-Rm(1,2))/(4*w);
            elseif Rm(1,1) >= Rm(2,2) && Rm(1,1) >= Rm(3,3)
                x = sqrt(1+Rm(1,1)-Rm(2,2)-Rm(3,3))/2;
                w = (Rm(3,2)-Rm(2,3))/(4*x);
                y = (Rm(1,2)+Rm(2,1))/(4*x);
                z = (Rm(1,3)+Rm(3,1))/(4*x);
            elseif Rm(2,2) >= Rm(3,3)
                y = sqrt(1-Rm(1,1)+Rm(2,2)-Rm(3,3))/2;
                w = (Rm(1,3)-Rm(3,1))/(4*y);
                x = (Rm(1,2)+Rm(2,1))/(4*y);
                z = (Rm(2,3)+Rm(3,2))/(4*y);
            else
                z = sqrt(1-Rm(1,1)-Rm(2,2)+Rm(3,3))/2;
                w = (Rm(2,1)-Rm(1,2))/(4*z);
                x = (Rm(1,3)+Rm(3,1))/(4*z);
                y = (Rm(2,3)+Rm(3,2))/(4*z);
            end
            q = [w x y z];
            if w < 0, q = -q; end
        end

        function R = quat2rot(q)
            %QUAT2ROT  Rotation matrix from a unit quaternion [w x y z].
            q = q(:)'/norm(q);
            w = q(1); x = q(2); y = q(3); z = q(4);
            R = [1-2*(y^2+z^2), 2*(x*y-w*z),   2*(x*z+w*y);
                 2*(x*y+w*z),   1-2*(x^2+z^2), 2*(y*z-w*x);
                 2*(x*z-w*y),   2*(y*z+w*x),   1-2*(x^2+y^2)];
        end

        function a = wrapPi(a)
            %WRAPPI  Wrap angle(s) to [-pi, pi).
            a = mod(a + pi, 2*pi) - pi;
        end

    end
end
