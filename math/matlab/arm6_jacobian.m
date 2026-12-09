function J = arm6_jacobian(q)
%ARM6_JACOBIAN  6x6 geometric Jacobian [v; w] of the TCP in the base frame.
%   column i:  Jv = z_{i-1} x (p_tcp - o_{i-1}),   Jw = z_{i-1}
[~, F] = arm6_fk(q);
pe = F(1:3,4,7);
J = zeros(6,6);
for i = 1:6
    z = F(1:3,3,i);  o = F(1:3,4,i);
    J(1:3,i) = cross(z, pe - o);
    J(4:6,i) = z;
end
end
