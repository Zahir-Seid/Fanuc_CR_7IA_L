function R = CR7PcbTrajectory(dt, bin)
%CR7PCBTRAJECTORY  Combined PCB inspection and sorting reference motion.
%   R = CR7PcbTrajectory() returns a 1 kHz joint reference for the CR-7iA/L
%   that plays the PCB-Inspector cycle: pick a board at the feeder, run a
%   serpentine inspection scan over the scan station, place the board in a
%   bin and return home. bin is 'ACCEPT' (default), 'REJECT' or 'REVIEW'.
%
%   R.t    time [s]                    R.q    joint angles [rad], Nx6
%   R.qd   joint rates [rad/s]         R.qdd  joint accelerations [rad/s^2]
%   R.p    flange position [mm]        R.seg  segment label per sample
%   R.T    total time [s]
%
%   Joint angles use the package convention (CR7Kinematics), which is the
%   Simscape model convention after the joint re-zero. The cell layout is a
%   documented assumption: no cell drawing exists, all stations are placed
%   inside the 911 mm reach and every sample is checked by IK.
%
%   See also CR7PcbDemo, CR7Kinematics, CR7Trajectory, CR7Dynamics.

if nargin < 1 || isempty(dt),  dt = 1e-3; end
if nargin < 2 || isempty(bin), bin = 'ACCEPT'; end
P = CR7Robot.data();

% --- cell layout, frame {0}, mm (documented assumption) ---
C.home = [600 0 420];
C.feed = [640 -260 120];
C.zscan = 330;
C.bin.ACCEPT = [420 520 120];
C.bin.REJECT = [300 -560 120];
C.bin.REVIEW = [700 100 120];
C.bin = C.bin.(upper(bin));
C.app = 150;                                  % approach height above a station

Rtool = CR7Robot.Rx(pi);                       % tool z down: approach from above

% --- motion list {type, from, to, dwell} ---
qhome = ikPick(Rtool, C.home, zeros(1,6));
M = { 'Q', zeros(1,6),        qhome,               1.5   % model start -> home
      'L', C.home,            C.feed + [0 0 C.app], 0
      'L', C.feed + [0 0 C.app], C.feed,           0
      'D', C.feed,            C.feed,              0.5   % suction on
      'L', C.feed,            C.feed + [0 0 C.app], 0 };
V = [440 160 C.zscan; 680 160 C.zscan; 680 220 C.zscan; ...
     440 220 C.zscan; 440 280 C.zscan; 680 280 C.zscan];
M(end+1,:) = {'L', C.feed + [0 0 C.app], V(1,:), 0};
for k = 2:size(V,1)
    M(end+1,:) = {'L', V(k-1,:), V(k,:), 0}; %#ok<AGROW>
end
M(end+1,:) = {'L', V(end,:),           C.bin + [0 0 C.app], 0};
M(end+1,:) = {'L', C.bin + [0 0 C.app], C.bin,              0};
M(end+1,:) = {'D', C.bin,              C.bin,               0.5};  % suction off
M(end+1,:) = {'L', C.bin,              C.bin + [0 0 C.app], 0};
M(end+1,:) = {'L', C.bin + [0 0 C.app], C.home,              0};

% --- sample the path -----------------------------------------------------
vmax = 600; amax = 2500;                       % mm/s, mm/s^2 (path scaling)
Q = []; T = []; SEG = {};
q = zeros(1,6);                               % the model starts at the package zero
first = true;
for k = 1:size(M,1)
    switch M{k,1}
        case 'Q'
            q0 = M{k,2}; q1 = M{k,3}; Tseg = M{k,4};
            n = max(round(Tseg/dt), 2);
            tt = linspace(0, Tseg, n).';
            qq = zeros(n,6);
            for i = 1:6
                a = CR7Trajectory.quintic(q0(i), q1(i), Tseg);
                qq(:,i) = CR7Trajectory.polyEval(a, tt);
            end
            for j = 1:n
                if j == 1 && ~first, continue; end
                Q(end+1,:) = qq(j,:); T(end+1,1) = 0; SEG{end+1} = sprintf('Q%d', k); %#ok<AGROW>
                first = false;
            end
            q = q1;
        case 'L'
            p0 = M{k,2}; p1 = M{k,3}; Lseg = norm(p1 - p0);
            Tseg = max([1.875*Lseg/vmax, sqrt(5.77*Lseg/amax), 0.4]);
            n = max(round(Tseg/dt), 2);
            tt = linspace(0, Tseg, n).';
            a = CR7Trajectory.quintic(0, 1, Tseg);
            s = CR7Trajectory.polyEval(a, tt);
            for j = 1:n
                if j == 1 && ~first, continue; end   % drop duplicate joins
                q = ikPick(Rtool, p0 + s(j)*(p1 - p0), q);
                Q(end+1,:) = q; T(end+1,1) = 0; SEG{end+1} = sprintf('L%d', k); %#ok<AGROW>
                first = false;
            end
        case 'D'
            n = max(round(M{k,4}/dt), 1);
            for j = 1:n
                Q(end+1,:) = q; T(end+1,1) = 0; SEG{end+1} = sprintf('D%d', k); %#ok<AGROW>
            end
    end
end
T = (0:size(Q,1)-1).'*dt;
Q = unwrap(Q, [], 1);                          % continuous angles (no +-pi jumps)

% --- smooth, then differentiate (zero-phase Hann filter, toolbox-free) ---
nw = max(round(0.021/dt), 3);
qs = filtHann(Q, nw);
qd = diffCols(qs, dt);
qd = filtHann(qd, nw);
qdd = diffCols(qd, dt);
qdd = filtHann(qdd, nw);

% --- diagnostics ---------------------------------------------------------
lim = all(Q >= P.qmin - 1e-9 & Q <= P.qmax + 1e-9, 2);
R.t = T; R.q = Q; R.qd = qd; R.qdd = qdd; R.seg = SEG; R.T = T(end);
R.qs = qs;
R.p = zeros(numel(T),3);
for k = 1:numel(T)
    Tk = CR7Kinematics.fk(Q(k,:)); R.p(k,:) = Tk(1:3,4).';
end
R.minSinQ5 = min(abs(sin(Q(:,5))));
R.limitsOk = all(lim);
R.layout = C; R.bin = upper(bin);
if ~all(lim)
    warning('CR7PcbTrajectory:limits', '%d samples outside the joint limits.', sum(~lim));
end
end

% ======================================================================
function q = ikPick(Rtool, p, qprev)
%IKPICK  IK at position p with orientation Rtool, closest to qprev.
T = [Rtool, p(:); 0 0 0 1];
[Q, ~, inlim] = CR7Kinematics.ik(T, qprev(4));
Q = Q(inlim,:);
if isempty(Q)
    error('CR7PcbTrajectory:noIK', 'No IK solution at p = [%g %g %g] mm.', p);
end
d = sum(CR7Robot.wrapPi(Q - qprev).^2, 2);
[~, i] = min(d);
q = Q(i,:);
end

function Y = filtHann(X, n)
%FILTHANN  Zero-phase Hann smoothing of every column (symmetric padding).
if n < 3, Y = X; return; end
w = hannLocal(n); w = w/sum(w);
pad = floor(n/2);
Y = zeros(size(X));
for c = 1:size(X,2)
    x = X(:,c);
    xp = [flipud(x(2:pad+1)); x; flipud(x(end-pad:end-1))];
    y = conv(xp, w, 'same');
    Y(:,c) = y(pad+1:pad+numel(x));
end
end

function w = hannLocal(n)
k = (0:n-1).';
w = 0.5 - 0.5*cos(2*pi*k/(n-1));
end

function D = diffCols(X, h)
%DIFFCOLS  Central differences per column (one-sided at the ends).
D = zeros(size(X));
D(1,:) = (X(2,:) - X(1,:))/h;
D(end,:) = (X(end,:) - X(end-1,:))/h;
if size(X,1) > 2
    D(2:end-1,:) = (X(3:end,:) - X(1:end-2,:))/(2*h);
end
end
