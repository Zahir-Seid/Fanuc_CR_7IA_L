function ok = CR7SmimportCheck(mdlFile)
%CR7SMIMPORTCHECK  Validate the repaired Simscape Multibody import.
%   ok = CR7SmimportCheck() checks matlab/CR7iAL_Assembly.slx against the
%   SolidWorks export in cad/solidworks/ and the package model. It verifies
%
%     * Z-up root rotation (Rx +90 deg) and gravity [0 0 -9.80665]
%     * joints named J1..J6 with datasheet limits from CR7Robot and
%       high-priority position targets at the package zero
%     * all nine STEP geometry files resolve
%     * the joint re-zero: at the CAD modelled pose the composed body
%       frames reproduce the SolidWorks instance transforms, i.e.
%       q_sim = q_pkg with no angle offsets
%     * the zero pose has the upper arm vertical, the arm starts at that
%       pose, and the closed loop holds it for 0.5 s
%
%   The controller is tau = tau_ff(t) + Kp.*(q_ref - q) + Kd.*(qd_ref - qd)
%   with a software torque limit; the check feeds it a hold reference at the
%   package zero. Position targets set only the initial pose, they do not
%   hold the arm while running.
%
%   The model repairs themselves are described in the notes for
%   CR7iAL_Assembly.slx. Returns true when every check passes.
%
%   See also CR7Differential.checkurdf, CR7Kinematics, CR7Robot.

if nargin < 1
    mdlFile = fullfile(fileparts(mfilename('fullpath')), 'CR7iAL_Assembly.slx');
end
[mdlDir, mdlName] = fileparts(mdlFile);
cadDir  = fullfile(mdlDir, '..', 'cad', 'solidworks');
xmlFile = fullfile(cadDir, 'CR7iAL_Assembly.xml');

% CAD mate readings at the modelled pose and the Simscape sign convention
% before the frame re-zero. After the re-zero q_sim = q_pkg, so the CAD
% pose is at q_pkg = s .* theta_asm.
theta_asm = [-29.257025974537616, 38.136244727548508, -62.251226472756379, ...
             -90.499708004448138, 8.2057479409765754, 20.376949241690347];
s = [-1 1 1 -1 1 -1];
% RevoluteJoint(k) index used by each package joint J1..J6.
k2J = [4 6 5 2 1 3];

parts = { 'x01_BasePlate_1_RIGID'
          'x02_BaseHousing_1_RIGID'
          'x03_Waist_1_RIGID'
          'x04_UpperArm_1_RIGID'
          'x05_ElbowHousing_1_RIGID'
          'x06_Forearm_1_RIGID'
          'x07_WristHousing_1_RIGID'
          'x08_ToolFlange_1_RIGID'
          'x09_VacuumGripper_1_RIGID' };

fprintf('--- Simscape import check: %s ---\n', mdlFile);

wasLoaded = bdIsLoaded(mdlName);
if ~wasLoaded
    load_system(mdlFile);
end
cleanup = onCleanup(@() closeIfNew(mdlName, wasLoaded)); %#ok<NASGU>

ws = get_param(mdlName, 'ModelWorkspace');
S  = ws.getVariable('smiData');
P  = CR7Robot.data();
ok = true;

% --- controller inputs: PD + gravity hold at the package zero ------------
% The model is a passive plant with a torque input per joint; the variables
% below must exist before any update or simulation.
sgn = [-1 1 1 -1 1 -1];                     % q_sim = s .* q_pkg
L   = CR7Dynamics.params();
[~, g0] = CR7Dynamics.MG(zeros(1,6), L);
prm = CR7Dynamics.gains(L, zeros(1,6), 30, 1, 1e-3);
ws  = get_param(mdlName, 'ModelWorkspace');
ws.assignin('q_ref',  timeseries(zeros(2,6), [0 0.5]));
ws.assignin('qd_ref', timeseries(zeros(2,6), [0 0.5]));
ws.assignin('tau_ff', timeseries(repmat((sgn(:).*g0(:)).', 2, 1), [0 0.5]));
ws.assignin('Kp',     prm.Kp(:).');
ws.assignin('Kd',     prm.Kd(:).');
ws.assignin('taumax', [120 160 120 30 20 10]);

% --- world ---
g  = str2num(get_param([mdlName '/MechanismConfiguration'], 'GravityVector')); %#ok<ST2NM>
eg = max(abs(g(:) - [0;0;-9.80665]));
fprintf('gravity   : [%g %g %g], err %.1e m/s^2\n', g, eg);
ok = ok && eg < 1e-9;

a17 = S.RigidTransform(17).angle;
x17 = S.RigidTransform(17).axis(:).' / norm(S.RigidTransform(17).axis);
e17 = abs(a17 - pi/2) + max(abs(x17 - [1 0 0]));
fprintf('root      : Rx(%.6f rad), err %.1e\n', a17, e17);
ok = ok && e17 < 1e-9;

% --- joints ---
jointOk = true; jointErr = 0;
for J = 1:6
    b  = [mdlName '/J' num2str(J)];
    k  = k2J(J);
    ll = str2double(get_param(b, 'LowerLimitBound'));
    ul = str2double(get_param(b, 'UpperLimitBound'));
    jointErr = max(jointErr, abs(ll - P.qmin(J)*180/pi));
    jointErr = max(jointErr, abs(ul - P.qmax(J)*180/pi));
    if ~strcmp(get_param(b, 'PositionTargetPriority'), 'High') || ...
       ~strcmp(get_param(b, 'PositionTargetValue'), ...
               sprintf('smiData.RevoluteJoint(%d).Rz.Pos', k)) || ...
       S.RevoluteJoint(k).Rz.Pos ~= 0
        jointOk = false;
    end
end
fprintf('joints    : J1..J6, datasheet limits, High targets at 0, err %.1e deg\n', jointErr);
ok = ok && jointOk && jointErr < 1e-6;

% --- geometry ---
set_param(mdlName, 'SimulationCommand', 'update');
miss = 0;
for i = 1:numel(parts)
    fn = get_param([mdlName '/' parts{i} '/Solid'], 'ExtGeomFileName');
    if isempty(which(fn))
        miss = miss + 1;
        fprintf('  MISS %s\n', fn);
    end
end
fprintf('geometry  : %d/%d STEP files resolve\n', numel(parts) - miss, numel(parts));
ok = ok && miss == 0;

% --- kinematics (re-zero) ---
[dmax, amax] = kinematics(S, xmlFile, k2J, s, theta_asm);
fprintf('kinematics: max dpos %.1e mm, max dang %.1e deg at CAD pose\n', dmax, amax);
ok = ok && dmax < 1e-6 && amax < 1e-6;

T0 = composeChain(S, containers.Map('KeyType','double','ValueType','double'));
d  = T0('04_UpperArm-1').R * [0;1;0];
elev = asind(max(-1, min(1, d(2))));
fprintf('zero pose : upper-arm elevation %.6f deg (expect 90)\n', elev);
ok = ok && abs(elev - 90) < 1e-6;

% --- simulation: closed-loop hold at the package zero -------------------
out = sim(mdlName, 'StopTime', '0.5');
% q_log is the joint sensor in SI units (rad); the Simscape log reports the
% joint display unit (degrees here), so it is not used.
ql  = out.q_log;
q0  = ql.Data(1,:);
qe  = max(abs(ql.Data), [], 1);
fprintf('start pose: max |q(0)| = %.1e rad\n', max(abs(q0)));
ok = ok && max(abs(q0)) < 1e-4;
fprintf('hold      : 0.5 s, max |q| = %.4f deg (PD + gravity)\n', max(qe)*180/pi);
ok = ok && max(qe)*180/pi < 0.5;

ctrlOk = true;
for J = 1:6
    ctrlOk = ctrlOk && strcmp(get_param([mdlName '/J' num2str(J)], ...
                                      'TorqueActuationMode'), 'InputTorque');
end
ctrlOk = ctrlOk && getSimulinkBlockHandle([mdlName '/tau_demux']) ~= -1 ...
                && getSimulinkBlockHandle([mdlName '/q_mux'])    ~= -1;
fprintf('plant     : torque input per joint, controller wired: %s\n', string(ctrlOk));
ok = ok && ctrlOk;

fprintf('result    : %s\n', string(ok));
end

% ======================================================================
function [dmax, amax] = kinematics(S, xmlFile, k2J, s, theta)
inst = readCadInstances(xmlFile);
qmap = containers.Map('KeyType','double','ValueType','double');
for J = 1:6
    qmap(k2J(J)) = s(J)*theta(J)*pi/180;
end
T = composeChain(S, qmap);
dmax = 0; amax = 0;
for i = 1:numel(inst)
    n = inst(i).name;
    if ~isKey(T, n), continue; end
    Tm = T(n);
    dmax = max(dmax, norm(Tm.t - inst(i).t));
    c = (trace(Tm.R.' * inst(i).R) - 1) / 2;
    amax = max(amax, acosd(max(-1, min(1, c))));
end
end

function T = composeChain(S, qmap)
%COMPOSECHAIN  Body poses in the CAD assembly frame at joint angles qmap.
bfB = containers.Map('KeyType','char','ValueType','double');
bfF = containers.Map('KeyType','char','ValueType','double');
for k = 1:numel(S.RigidTransform)
    id  = char(S.RigidTransform(k).ID);
    tok = regexp(id, '^([BF])\[(.+)\]$', 'tokens', 'once');
    if isempty(tok), continue; end
    if tok{1} == 'B', bfB(tok{2}) = k; else, bfF(tok{2}) = k; end
end

revParent = {}; revChild = {}; revK = [];
for k = 1:numel(S.RevoluteJoint)
    id = char(S.RevoluteJoint(k).ID);
    parts = regexp(id, '^\[(.+):-:(.+)\]$', 'tokens', 'once');
    revParent{end+1} = parts{1}; %#ok<AGROW>
    revChild{end+1}  = parts{2}; %#ok<AGROW>
    revK(end+1)      = k;        %#ok<AGROW>
end
revSet = containers.Map('KeyType','char','ValueType','logical');
for i = 1:numel(revParent)
    revSet([revParent{i} ':-:' revChild{i}]) = true;
end

T = containers.Map('KeyType','char','ValueType','any');
T('01_BasePlate-1') = struct('R', eye(3), 't', [0;0;0]);
changed = true;
while changed
    changed = false;
    ks = bfB.keys;
    for i = 1:numel(ks)
        key = ks{i};
        if isKey(revSet, key), continue; end
        parts = strsplit(key, ':-:');
        p = parts{1}; c = parts{2};
        if isKey(T, p) && ~isKey(T, c)
            Rp = T(p).R; tp = T(p).t;
            [RB, tB] = rtR(S, bfB(key));
            [RF, tF] = rtR(S, bfF(key));
            T(c) = struct('R', Rp*RB*RF.', ...
                          't', tp + Rp*tB - Rp*RB*RF.'*tF);
            changed = true;
        end
    end
    for i = 1:numel(revParent)
        p = revParent{i}; c = revChild{i};
        if isKey(T, p) && ~isKey(T, c)
            Rp = T(p).R; tp = T(p).t;
            key = [p ':-:' c];
            [RB, tB] = rtR(S, bfB(key));
            [RF, tF] = rtR(S, bfF(key));
            q = 0;
            if isKey(qmap, revK(i)), q = qmap(revK(i)); end
            Rz = CR7Robot.Rz(q);
            T(c) = struct('R', Rp*RB*Rz*RF.', ...
                          't', tp + Rp*tB - Rp*RB*Rz*RF.'*tF);
            changed = true;
        end
    end
end
end

function [R, t] = rtR(S, k)
a  = S.RigidTransform(k).angle;
ax = S.RigidTransform(k).axis(:);
if a == 0 || norm(ax) == 0
    R = eye(3);
else
    n = ax / norm(ax);
    K = [0 -n(3) n(2); n(3) 0 -n(1); -n(2) n(1) 0];
    R = eye(3) + sin(a)*K + (1 - cos(a))*(K*K);
end
t = S.RigidTransform(k).translation(:);
end

function inst = readCadInstances(xmlFile)
dom = xmlread(xmlFile);
nl  = dom.getElementsByTagNameNS('*', 'Instance');
if nl.getLength() == 0
    nl = dom.getElementsByTagName('Instance');
end
inst = struct('name', {}, 'R', {}, 't', {});
for i = 0:nl.getLength()-1
    e    = nl.item(i);
    name = char(e.getAttribute('name'));
    tr   = firstTag(e, 'Transform');
    R    = reshape(sscanf(char(firstTag(tr, 'Rotation').getTextContent()), '%f'), 3, 3).';
    t    = sscanf(char(firstTag(tr, 'Translation').getTextContent()), '%f') * 1000;
    inst(end+1) = struct('name', name, 'R', R, 't', t); %#ok<AGROW>
end
end

function node = firstTag(parent, name)
nl = parent.getElementsByTagNameNS('*', name);
if nl.getLength() == 0
    nl = parent.getElementsByTagName(name);
end
node = nl.item(0);
end

function closeIfNew(mdlName, wasLoaded)
if ~wasLoaded && bdIsLoaded(mdlName)
    close_system(mdlName, 0);
end
end
