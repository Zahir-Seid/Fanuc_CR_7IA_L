classdef CR7Dynamics
%CR7DYNAMICS  Rigid-body dynamics and joint control of the CR-7iA/L.
%
%   Dynamics (Section 10 of the report)
%     L          = CR7Dynamics.params(opts)       CAD link parameters in the DH frames
%     [R,o]      = CR7Dynamics.frames(q)          link rotations and origins [m]
%     [M,g]      = CR7Dynamics.MG(q,L)            inertia matrix and gravity vector
%     [C,dM]     = CR7Dynamics.coriolis(q,qd,L)   Christoffel matrix and dM/dq_k
%     tau        = CR7Dynamics.rne(q,qd,qdd,L)    recursive Newton-Euler
%     tau        = CR7Dynamics.inverse(q,qd,qdd,L,Fv)
%     [t,X]      = CR7Dynamics.forward(q0,qd0,tauFun,tspan,L)
%     P          = CR7Dynamics.potential(q,L)
%     E          = CR7Dynamics.energy(q,qd,L)
%
%   Control (joint-space study)
%     prm        = CR7Dynamics.gains(Lmodel,qref,wn,zeta,Ts)
%     [tau,I]    = CR7Dynamics.ctrlPID(q,qd,qr,qdr,qddr,I,prm)
%     [tau,I]    = CR7Dynamics.ctrlPDGravity(...)
%     [tau,I]    = CR7Dynamics.ctrlComputedTorque(...)
%     [qr,qdr,qddr] = CR7Dynamics.ctrlRef(t,qA,qB,T)
%     res        = CR7Dynamics.simControl(ctrl,prm,Lplant,Fv,ref,q0,Tsim)
%     R          = CR7Dynamics.demoControl(doPlot,figdir)
%
%   The link parameters are a SolidWorks estimate: 55.000 kg robot plus a
%   0.409 kg vacuum plate, not measured FANUC data. The CAD is a solid
%   aluminium model at 2.70 g/cm^3, so the masses follow from the geometry;
%   motors, gearboxes and hollow castings are not modelled. Units are SI:
%   kg, m, s, N, N*m.
%
%   opts.Jref adds a constant reflected actuator inertia (motor plus gearbox)
%   to each joint. FANUC publishes neither rotor inertia nor gear ratio, so
%   the default is zero and any non-zero value is an assumption.
%
%   See also CR7Robot, CR7Kinematics, CR7Trajectory, run_manuscript.

    methods (Static)

        function L = params(opts)
            %PARAMS  Dynamic parameters of the six moving links in their DH frames.
            %   L(i).m mass, L(i).c COM in frame {i} [m], L(i).I inertia about the COM [kg m^2].
            %   The robot is 55.000 kg; the 0.409 kg vacuum plate is merged into link 6.
            %   opts.gripper    : include the vacuum plate (default true).
            %   opts.mass_scale : scale masses and inertias (e.g. 0.9 for a model error).
            %   opts.payload    : payload mass [kg] merged into link 6. The rated 7 kg
            %                     includes the tool, so use opts.gripper = false.
            %   opts.payload_c  : payload COM in frame {6} [m], default [0;0;0.1].
            %   opts.Jref       : reflected actuator inertia per joint [kg m^2],
            %                     added to M; default zeros (FANUC publishes none).
            if nargin < 1, opts = struct(); end
            if ~isfield(opts,'gripper'),    opts.gripper = true; end
            if ~isfield(opts,'mass_scale'), opts.mass_scale = 1; end
            if ~isfield(opts,'payload'),    opts.payload = 0; end
            if ~isfield(opts,'payload_c'),  opts.payload_c = [0;0;0.1]; end
            if ~isfield(opts,'Jref'),       opts.Jref = zeros(1,6); end

            % CAD data: mass [g], COM [mm] (X fwd, Y up, Z lateral, origin on
            % the mounting surface), [Lxx Lxy Lxz Lyy Lyz Lzz] [g mm^2] at the
            % COM, SolidWorks "positive tensor notation". The CAD is a solid
            % aluminium model (2.70 g/cm^3), so the masses follow from the
            % geometry; the vacuum-plate inertia is the CAD tensor, not a box.
            mass_g = [ 9227.23; 20737.20; 3070.48; 8156.67; 995.0; 282.84; 409.23];
            com_mm = [ 12.77   369.59   0;
                        50.00   622.85   0;
                        71.57   915.75   0;
                       294.95   932.00   0;
                       471.60   932.00   0;
                      525.9997 932.0000 0;
                      565.4647 932.9193 0 ];
            Lm = [ 69411634.49   10872935.83   0          52177541.32   0          60658660.47;
                  432034546.93           0          0          58633094.60   0         440458754.77;
                    5564731.29    1483067.32   0           5666238.31   0           8250170.61;
                   13237787.86           0          0          81384384.34   0          80292024.01;
                     805400.0           0.032     -0.052      831200.0     0.702      843000.0;
                     134405.12          0          0              98079.55  0           98079.55;
                     638031.40          0          0             386139.38 -201.369    281408.45 ];
            if opts.gripper
                groups = {1, 2, 3, 4, 5, [6 7]};           % CAD parts of links 1..6
            else
                groups = {1, 2, 3, 4, 5, 6};
            end
            Ccad = [1 0 0; 0 0 -1; 0 1 0];                 % CAD -> frame {0}

            [~, Tf] = CR7Kinematics.fk(zeros(1,6));        % CAD is in the zero pose
            for i = 1:6
                idx = groups{i};
                m = sum(mass_g(idx));
                c = (mass_g(idx).'*com_mm(idx,:)/m).';
                I = zeros(3);
                for k = idx
                    Lk = Lm(k,:);
                    Tk = [Lk(1) -Lk(2) -Lk(3);
                         -Lk(2)  Lk(4) -Lk(5);
                         -Lk(3) -Lk(5)  Lk(6)];            % negate products of inertia
                    d = com_mm(k,:).' - c;
                    I = I + Tk + mass_g(k)*((d.'*d)*eye(3) - d*d.');   % parallel axis
                end
                c0 = Ccad*c - [0;0;127];                   % origin of {0} is 127 mm above the mounting surface
                I0 = Ccad*I*Ccad.';
                R = Tf(1:3,1:3,i+1); o = Tf(1:3,4,i+1);
                L(i).m = m/1000*opts.mass_scale;
                L(i).c = R.'*(c0 - o)/1000;
                L(i).I = R.'*I0*R*1e-9*opts.mass_scale;
                L(i).Jref = opts.Jref(i);
            end
            if opts.payload > 0                           % merge payload into link 6
                mp = opts.payload; pc = opts.payload_c(:);
                m6 = L(6).m; c6 = L(6).c; I6 = L(6).I;
                mt = m6 + mp; cn = (m6*c6 + mp*pc)/mt;
                L(6).I = I6 ...
                       + m6*((c6-cn).'*(c6-cn)*eye(3) - (c6-cn)*(c6-cn).') ...
                       + mp*((pc-cn).'*(pc-cn)*eye(3) - (pc-cn)*(pc-cn).');
                L(6).m = mt; L(6).c = cn;
            end
        end

        function [R, o] = frames(q)
            %FRAMES  Rotations R{i+1} and origins o{i+1} [m] of frames {0}..{6}.
            [~, Tf] = CR7Kinematics.fk(q(:).');
            R = cell(7,1); o = cell(7,1);
            for i = 1:7
                R{i} = Tf(1:3,1:3,i);
                o{i} = Tf(1:3,4,i)/1000;
            end
        end

        function [M, g] = MG(q, L)
            %MG  Inertia matrix M(q) [kg m^2] and gravity vector g(q) [N m].
            G = 9.81; [R, o] = CR7Dynamics.frames(q);
            M = zeros(6); g = zeros(6,1);
            for i = 1:6
                pc = o{i+1} + R{i+1}*L(i).c;
                Jv = zeros(3,6); Jw = zeros(3,6);
                for j = 1:i
                    z = R{j}(:,3);                     % joint j axis = z_{j-1}
                    Jv(:,j) = cross(z, pc - o{j}); Jw(:,j) = z;
                end
                Iw = R{i+1}*L(i).I*R{i+1}.';
                M = M + L(i).m*(Jv.'*Jv) + Jw.'*Iw*Jw;
                g = g + L(i).m*(Jv.'*[0;0;G]);
            end
            if isfield(L,'Jref')
                M = M + diag([L.Jref]);                % reflected actuator inertia
            end
        end

        function [C, dM] = coriolis(q, qd, L)
            %CORIOLIS  Christoffel matrix; dM{k} = dM/dq_k by central differences.
            q = q(:).'; qd = qd(:); h = 1e-6; dM = cell(6,1);
            for k = 1:6
                e = zeros(1,6); e(k) = h;
                dM{k} = (CR7Dynamics.MG(q+e, L) - CR7Dynamics.MG(q-e, L))/(2*h);
            end
            C = zeros(6);
            for k = 1:6
                for j = 1:6
                    s = 0;
                    for i = 1:6
                        s = s + 0.5*(dM{i}(k,j) + dM{j}(k,i) - dM{k}(i,j))*qd(i);
                    end
                    C(k,j) = s;
                end
            end
        end

        function tau = rne(q, qd, qdd, L)
            %RNE  Recursive Newton-Euler inverse dynamics (base-frame vectors).
            G = 9.81; [R, o] = CR7Dynamics.frames(q); qd = qd(:); qdd = qdd(:);
            w = zeros(3,1); al = zeros(3,1); ao = [0;0;G];
            F = cell(6,1); N = cell(6,1);
            for i = 1:6
                z = R{i}(:,3);
                wn  = w + z*qd(i);
                aln = al + z*qdd(i) + cross(w, z*qd(i));
                r  = o{i+1} - o{i};
                rc = o{i+1} + R{i+1}*L(i).c - o{i};
                ac = ao + cross(aln, rc) + cross(wn, cross(wn, rc));
                ao = ao + cross(aln, r)  + cross(wn, cross(wn, r));
                Iw = R{i+1}*L(i).I*R{i+1}.';
                F{i} = L(i).m*ac;
                N{i} = Iw*aln + cross(wn, Iw*wn);
                w = wn; al = aln;
            end
            f = zeros(3,1); n = zeros(3,1); tau = zeros(6,1);
            for i = 6:-1:1
                rc = o{i+1} + R{i+1}*L(i).c - o{i};
                r  = o{i+1} - o{i};
                n = N{i} + cross(rc, F{i}) + n + cross(r, f);
                f = F{i} + f;
                tau(i) = R{i}(:,3).'*n;
            end
            if isfield(L,'Jref')
                tau = tau + [L.Jref].'.*qdd;           % reflected actuator inertia
            end
        end

        function tau = inverse(q, qd, qdd, L, Fv)
            %INVERSE  tau = M*qdd + C*qd + g (+ Fv.*qd if Fv is given). Column output.
            if nargin < 5, Fv = zeros(6,1); end
            [M, g] = CR7Dynamics.MG(q, L);
            C = CR7Dynamics.coriolis(q, qd, L);
            tau = M*qdd(:) + C*qd(:) + g + Fv(:).*qd(:);
        end

        function [t, X] = forward(q0, qd0, tauFun, tspan, L)
            %FORWARD  Integrate qdd = M \\ (tau - C*qd - g) with ode45; X = [q; qd].
            if isempty(tauFun), tauFun = @(t,q,qd) zeros(6,1); end
            opts = odeset('RelTol',1e-10,'AbsTol',1e-12);
            [t, X] = ode45(@(tt,x) CR7Dynamics.forwardRhs(tt,x,tauFun,L), ...
                           tspan, [q0(:); qd0(:)], opts);
        end

        function dx = forwardRhs(t, x, tauFun, L)
            %FORWARDRHS  State derivative for forward dynamics. Internal helper.
            q = x(1:6); qd = x(7:12);
            [M, g] = CR7Dynamics.MG(q.', L);
            C = CR7Dynamics.coriolis(q.', qd, L);
            dx = [qd; M \ (tauFun(t,q,qd) - C*qd - g)];
        end

        function P = potential(q, L)
            %POTENTIAL  Gravitational potential energy [J].
            G = 9.81; [R, o] = CR7Dynamics.frames(q); P = 0;
            for i = 1:6
                pc = o{i+1} + R{i+1}*L(i).c;
                P = P + L(i).m*G*pc(3);
            end
        end

        function E = energy(q, qd, L)
            %ENERGY  Kinetic plus potential energy [J].
            M = CR7Dynamics.MG(q, L);
            E = 0.5*(qd(:).'*M*qd(:)) + CR7Dynamics.potential(q, L);
        end

        function [mom, inr] = payloadLoads(payload, payload_c, n)
            %PAYLOADLOADS  Worst-case load moment and inertia on each joint axis.
            %   [mom,inr] = CR7Dynamics.payloadLoads(payload,payload_c,n) adds
            %   payload [kg] as a point mass at payload_c in frame {6}, sweeps n
            %   random poses and returns the largest gravity moment [N m] and the
            %   largest added inertia [kg m^2] on each axis. Gravity torque and M
            %   are linear in the load, so the load term is the difference between
            %   the loaded and the unloaded model.
            if nargin < 3, n = 2000; end
            L0 = CR7Dynamics.params(struct('gripper', false, 'payload', 0));
            Lp = CR7Dynamics.params(struct('gripper', false, 'payload', payload, ...
                                           'payload_c', payload_c));
            mom = zeros(1,6); inr = zeros(1,6);
            s = rng; rng(0);
            for k = 1:n
                q = (2*rand(1,6)-1)*pi;
                [M0, g0] = CR7Dynamics.MG(q, L0);
                [Mp, gp] = CR7Dynamics.MG(q, Lp);
                mom = max(mom, abs((gp - g0).'));
                inr = max(inr, abs(diag(Mp - M0).'));
            end
            rng(s);
        end

        function prm = gains(Lmodel, qref, wn, zeta, Ts)
            %GAINS  Gains from diag(M(qref)) of the controller model.
            %   PID: Kp = wn^2*Jd, Kd = 2*zeta*wn*Jd, Ki = Kp*wn/5.
            %   Computed torque: scalar wn^2 and 2*zeta*wn.
            M = CR7Dynamics.MG(qref(:).', Lmodel); Jd = diag(M);
            prm.Kp = Jd*wn^2; prm.Kd = 2*zeta*wn*Jd; prm.Ki = prm.Kp*wn/5;
            prm.wn = wn; prm.zeta = zeta; prm.Ts = Ts; prm.Imax = 200;
            prm.Lmodel = Lmodel;
        end

        function [tau, I] = ctrlPID(q, qd, qr, qdr, qddr, I, prm) %#ok<INUSD>
            %CTRLPID  Independent joint PID: no model, coupling and gravity are disturbances.
            e = qr - q; ed = qdr - qd;
            I = min(max(I + prm.Ki.*e*prm.Ts, -prm.Imax), prm.Imax);
            tau = prm.Kp.*e + prm.Kd.*ed + I;
        end

        function [tau, I] = ctrlPDGravity(q, qd, qr, qdr, qddr, I, prm) %#ok<INUSD>
            %CTRLPDGRAVITY  Independent PD per joint plus gravity compensation.
            e = qr - q; ed = qdr - qd;
            [~, g] = CR7Dynamics.MG(q(:).', prm.Lmodel);
            tau = prm.Kp.*e + prm.Kd.*ed + g;
        end

        function [tau, I] = ctrlComputedTorque(q, qd, qr, qdr, qddr, I, prm) %#ok<INUSD>
            %CTRLCOMPUTEDTORQUE  tau = M*a + C*qd + g with a = qddr + Kd*ed + Kp*e.
            e = qr - q; ed = qdr - qd;
            a = qddr + 2*prm.zeta*prm.wn*ed + prm.wn^2*e;
            tau = CR7Dynamics.rne(q(:).', qd, a, prm.Lmodel);
        end

        function [qr, qdr, qddr] = ctrlRef(t, qA, qB, T)
            %CTRLREF  Quintic rest-to-rest qA -> qB in T seconds, then hold.
            if t >= T
                qr = qB(:); qdr = zeros(6,1); qddr = zeros(6,1); return;
            end
            qr = zeros(6,1); qdr = qr; qddr = qr;
            for i = 1:6
                a = CR7Trajectory.quintic(qA(i), qB(i), T);
                qr(i) = CR7Trajectory.polyEval(a, t);
                qdr(i) = CR7Trajectory.polyEval(a, t, 1);
                qddr(i) = CR7Trajectory.polyEval(a, t, 2);
            end
        end

        function res = simControl(ctrl, prm, Lplant, Fv, ref, q0, Tsim)
            %SIMCONTROL  Sampled controller (ZOH) and rigid-body plant, RK4 per sample.
            Ts = prm.Ts; n = round(Tsim/Ts);
            q = q0(:); qd = zeros(6,1); I = zeros(6,1);
            res.t = zeros(n,1); res.q = zeros(n,6); res.qr = zeros(n,6); res.tau = zeros(n,6);
            for k = 1:n
                t = (k-1)*Ts; [qr, qdr, qddr] = ref(t);
                [tau, I] = ctrl(q, qd, qr, qdr, qddr, I, prm);
                res.t(k) = t; res.q(k,:) = q.'; res.qr(k,:) = qr.'; res.tau(k,:) = tau.';
                k1q = qd;            k1v = CR7Dynamics.plantAcc(q,             qd,             tau, Lplant, Fv);
                k2q = qd + Ts/2*k1v; k2v = CR7Dynamics.plantAcc(q + Ts/2*k1q, qd + Ts/2*k1v, tau, Lplant, Fv);
                k3q = qd + Ts/2*k2v; k3v = CR7Dynamics.plantAcc(q + Ts/2*k2q, qd + Ts/2*k2v, tau, Lplant, Fv);
                k4q = qd + Ts*k3v;   k4v = CR7Dynamics.plantAcc(q + Ts*k3q,   qd + Ts*k3v,   tau, Lplant, Fv);
                q  = q  + Ts/6*(k1q + 2*k2q + 2*k3q + k4q);
                qd = qd + Ts/6*(k1v + 2*k2v + 2*k3v + k4v);
            end
            res.e = (res.qr - res.q)*180/pi;              % tracking error [deg]
        end

        function a = plantAcc(q, qd, tau, Lplant, Fv)
            %PLANTACC  Rigid-body acceleration with viscous friction. Internal helper.
            M = CR7Dynamics.MG(q.', Lplant);
            bias = CR7Dynamics.rne(q.', qd, zeros(6,1), Lplant);   % C*qd + g
            a = M \ (tau - bias - Fv(:).*qd);
        end

        function R = demoControl(doPlot, figdir)
            %DEMOCONTROL  3 controllers x 3 scenarios, 1 kHz, 3 s. Takes minutes.
            %   R{s,c} holds t, q, qr, tau and e [deg]. Reference max|e| [deg]:
            %   S1 PID 0.0465 0.480 1.29 0.298 4.13 0.0667,
            %   S1 PD+g 0.0834 0.0200 0.0359 0.136 0.112 0.0446, S1 CT <=0.001;
            %   S2 PID 0.043 0.511 1.12 0.630 2.45 0.043, S2 PD+g 0.077 0.056
            %   0.067 0.308 0.062 0.072, S2 CT 0.013 0.114 0.190 0.080 0.107 0.055;
            %   S3 PID 0.044 0.510 1.12 0.624 2.44 0.049, S3 PD+g 0.084 0.053
            %   0.079 0.320 0.070 0.101, S3 CT 0.061 0.113 0.189 0.306 0.138 0.231.
            if nargin < 1, doPlot = true; end
            if nargin < 2, figdir = ''; end
            d2r = pi/180;
            qA = [-20 25 -55 10 60 -30]*d2r;
            qB = [25 35 -75 -15 70 40]*d2r;
            T = 2; Tsim = 3; Ts = 1e-3;
            ref = @(t) CR7Dynamics.ctrlRef(t, qA, qB, T);

            Lnom    = CR7Dynamics.params();
            Lpay    = CR7Dynamics.params(struct('gripper', false, 'payload', 7));
            Lmodel2 = CR7Dynamics.params(struct('gripper', false, 'payload', 7, ...
                                                'mass_scale', 0.9));
            Ffric   = [3; 3; 1.5; 0.2; 0.2; 0.0001];

            scen = {'S1 nominal (plant = model)',       Lnom, Lnom,    zeros(6,1);
                    'S2 arm mass error, payload known', Lpay, Lmodel2, zeros(6,1);
                    'S3 as S2 + unmodelled friction',   Lpay, Lmodel2, Ffric};
            ctrls = {'independent PID',    @CR7Dynamics.ctrlPID;
                     'PD + gravity comp.', @CR7Dynamics.ctrlPDGravity;
                     'computed torque',    @CR7Dynamics.ctrlComputedTorque};
            R = cell(size(scen,1), size(ctrls,1));
            fprintf('control study: %d scenarios x %d controllers, %.1f s at %.0f Hz\n', ...
                    size(scen,1), size(ctrls,1), Tsim, 1/Ts);
            for s = 1:size(scen,1)
                prm = CR7Dynamics.gains(scen{s,3}, qA, 30, 1, Ts);
                fprintf('\n== %s\n   diag M(qA) = %s\n   Kp = %s\n', scen{s,1}, ...
                        mat2str(diag(CR7Dynamics.MG(qA, scen{s,3})).', 4), ...
                        mat2str(prm.Kp.', 4));
                for c = 1:size(ctrls,1)
                    fprintf('   running %-18s ... ', ctrls{c,1});
                    tRun = tic;
                    lg = CR7Dynamics.simControl(ctrls{c,2}, prm, scen{s,2}, ...
                                                scen{s,4}, ref, qA, Tsim);
                    tRun = toc(tRun);
                    fprintf('%.1f s\n', tRun);
                    R{s,c} = lg;
                    fprintf('%-20s max|e| [deg]    = %s\n', ctrls{c,1}, mat2str(max(abs(lg.e)), 3));
                    fprintf('%-20s rms   [deg]     = %s\n', '', mat2str(sqrt(mean(lg.e.^2)), 3));
                    fprintf('%-20s final|e| [deg]  = %s\n', '', mat2str(abs(lg.e(end,:)), 3));
                    fprintf('%-20s peak|tau| [N m] = %s\n', '', mat2str(max(abs(lg.tau)), 4));
                end
            end

            % Reflected actuator inertia is not published by FANUC. Show what it does.
            fprintf('\n== Sensitivity: reflected actuator inertia (S3, computed torque)\n');
            for jw = [0 0.01 0.1]
                Jr = zeros(1,6); Jr(4:6) = jw;
                Lp = CR7Dynamics.params(struct('gripper', false, 'payload', 7, ...
                                               'Jref', Jr));
                Lm = CR7Dynamics.params(struct('gripper', false, 'payload', 7, ...
                                               'mass_scale', 0.9, 'Jref', Jr));
                prm = CR7Dynamics.gains(Lm, qA, 30, 1, Ts);
                lg = CR7Dynamics.simControl(@CR7Dynamics.ctrlComputedTorque, prm, ...
                                            Lp, Ffric, ref, qA, Tsim);
                fprintf('   Jref(4:6) = %-5.2f kg m^2  max|e| [deg] = %s\n', ...
                        jw, mat2str(max(abs(lg.e)), 3));
            end

            if ~doPlot, return; end
            for s = 1:size(scen,1)
                figure(9+s); clf;
                set(gcf, 'Name', scen{s,1});
                for c = 1:3
                    lg = R{s,c};
                    subplot(2,3,c);
                    plot(lg.t, lg.e); grid on;
                    title([ctrls{c,1} ' - error [deg]']); xlabel('t [s]');
                    subplot(2,3,3+c);
                    plot(lg.t, lg.tau); grid on;
                    title([ctrls{c,1} ' - torque [N m]']); xlabel('t [s]');
                end
                subplot(2,3,1);
                legend('q_1','q_2','q_3','q_4','q_5','q_6','Location','best');
                annotation('textbox', [0.3 0.95 0.4 0.05], 'String', scen{s,1}, ...
                           'EdgeColor', 'none', 'HorizontalAlignment', 'center');
            end
            W = zeros(size(scen,1), size(ctrls,1));
            for s = 1:size(scen,1)
                for c = 1:3, W(s,c) = max(max(abs(R{s,c}.e))); end
            end
            figure(13); clf;
            bar(W); grid on;
            set(gca,'XTickLabel', {'S1','S2','S3'});
            ylabel('max |e| over all joints [deg]');
            legend(ctrls(:,1), 'Location', 'northwest');
            title('Worst tracking error');
            set(gcf,'Name','Control summary');

            figure(14); clf;
            set(gcf,'Position',[100 100 1000 620]);
            for c = 1:3
                subplot(2,3,c);
                plot(R{1,c}.t, R{1,c}.e); grid on;
                title([ctrls{c,1} ' - S1 error [deg]']); xlabel('t [s]');
                subplot(2,3,3+c);
                plot(R{3,c}.t, R{3,c}.e); grid on;
                title([ctrls{c,1} ' - S3 error [deg]']); xlabel('t [s]');
            end
            subplot(2,3,1);
            legend('q_1','q_2','q_3','q_4','q_5','q_6','Location','best');
            annotation('textbox', [0.3 0.95 0.4 0.05], ...
                       'String', 'S1 (top) and S3 (bottom)', ...
                       'EdgeColor', 'none', 'HorizontalAlignment', 'center');
            set(gcf,'Name','Control errors S1 and S3');

            if ~isempty(figdir)
                names = {'fig10_control_s1','fig11_control_s2', ...
                         'fig12_control_s3','fig13_control_summary'};
                for k = 1:4
                    print(9+k, '-dpng', '-r150', fullfile(figdir, [names{k} '.png']));
                    print(9+k, '-dpdf', '-bestfit', fullfile(figdir, [names{k} '.pdf']));
                end
                print(13, '-dpdf', '-bestfit', fullfile(figdir, 'f17_control_summary.pdf'));
                print(14, '-dpdf', '-bestfit', fullfile(figdir, 'f16_control_errors.pdf'));
            end
        end

    end
end
