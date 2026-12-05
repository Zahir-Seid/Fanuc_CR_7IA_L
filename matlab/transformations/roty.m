function R = roty(a)
%ROTY 4x4 homogeneous rotation about Y by angle a (radians).
R = [ cos(a) 0 sin(a) 0;
      0      1 0      0;
     -sin(a) 0 cos(a) 0;
      0      0 0      1];
end
