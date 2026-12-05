function R = rotz(a)
%ROTZ 4x4 homogeneous rotation about Z by angle a (radians).
R = [cos(a) -sin(a) 0 0;
     sin(a)  cos(a) 0 0;
     0       0      1 0;
     0       0      0 1];
end
