function [T, frames] = arm6_fk(q)
%ARM6_FK  Forward kinematics from the DH table.
%   T      = 4x4 pose of the TCP in the base frame
%   frames = 4x4x7 array: frames(:,:,i+1) is DH frame i (frames(:,:,1) = base)
P = arm6_params();
T = eye(4);
frames = zeros(4,4,7);
frames(:,:,1) = T;
for i = 1:6
    a = P.DH(i,1); alpha = P.DH(i,2); d = P.DH(i,3); th = q(i) + P.DH(i,4);
    A = [cos(th) -sin(th)*cos(alpha)  sin(th)*sin(alpha) a*cos(th);
         sin(th)  cos(th)*cos(alpha) -cos(th)*sin(alpha) a*sin(th);
         0        sin(alpha)          cos(alpha)         d;
         0        0                   0                  1];
    T = T * A;
    frames(:,:,i+1) = T;
end
end
