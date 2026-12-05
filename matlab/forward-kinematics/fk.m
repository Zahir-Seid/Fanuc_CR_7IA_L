function T = fk(q)
%FK Forward kinematics for the FANUC CR-7iA/L (base_link -> tool0).
%   Q is a 6-vector of joint angles in radians. Returns a 4x4 transform.
%
%   NOTE: link offsets are approximate and mirror
%   ros2_ws/src/fanuc_cr7ia_l_description/urdf/common/properties.xacro.

    if numel(q) ~= 6
        error('fk:badInput', 'q must have 6 elements.');
    end

    q1 = q(1); q2 = q(2); q3 = q(3);
    q4 = q(4); q5 = q(5); q6 = q(6);

    % Link offsets (m) -- keep in sync with properties.xacro.
    base_z = 0.15;   % base_link -> joint_1
    d1     = 0.20;   % joint_1  -> joint_2 (shoulder)
    a2     = 0.34;   % joint_2  -> joint_3 (upper arm)
    a3     = 0.40;   % joint_3  -> joint_4 (forearm)
    d4     = 0.05;   % joint_4  -> joint_5
    d5     = 0.05;   % joint_5  -> joint_6
    d6     = 0.02;   % joint_6  -> tool0

    T = transl(0, 0, base_z) ...
        * rotz(q1) * transl(0, 0, d1) ...
        * roty(q2) * transl(0, 0, a2) ...
        * roty(q3) * transl(0, 0, a3) ...
        * rotz(q4) * transl(0, 0, d4) ...
        * roty(q5) * transl(0, 0, d5) ...
        * rotz(q6) * transl(0, 0, d6);
end
