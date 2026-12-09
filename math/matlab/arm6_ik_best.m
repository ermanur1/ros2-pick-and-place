function q = arm6_ik_best(T, qnear)
%ARM6_IK_BEST  The IK solution inside the joint limits that is closest to qnear.
P = arm6_params();
wrapA = @(a) mod(a + pi, 2*pi) - pi;
q = []; best = inf;
sols = arm6_ik(T);
for k = 1:size(sols,1)
    s = sols(k,:);
    for j = [1 4 6]                          % periodic joints: take the nearest copy
        s(j) = qnear(j) + wrapA(s(j) - qnear(j));
    end
    if any(s < P.qmin) || any(s > P.qmax), continue; end
    c = sum((s - qnear).^2);
    if c < best, best = c; q = s; end
end
end
