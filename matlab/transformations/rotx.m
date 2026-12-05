function R = rotx(a)
%ROTX 4x4 homogeneous rotation about X by angle a (radians).
R = [1 0 0 0;
     0 cos(a) -sin(a) 0;
     0 sin(a)  cos(a) 0;
     0 0 0 1];
end
