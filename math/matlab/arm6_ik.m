function sols = arm6_ik(T)
%ARM6_IK  All closed-form IK solutions (up to 8 rows of [q1..q6]).
%   Kinematic decoupling: wrist centre -> q1,q2,q3 ; remaining rotation -> q4,q5,q6
P = arm6_params();
R = T(1:3,1:3);  p = T(1:3,4);
pw = p - P.d6 * R(:,3);                     % wrist centre
Rz = @(t) [cos(t) -sin(t) 0; sin(t) cos(t) 0; 0 0 1];
Ry = @(t) [cos(t) 0 sin(t); 0 1 0; -sin(t) 0 cos(t)];
wrapA = @(a) mod(a + pi, 2*pi) - pi;
sols = zeros(0,6);

for shoulder = [1 -1]
    q1 = atan2(shoulder*pw(2), shoulder*pw(1));
    r  = shoulder * hypot(pw(1), pw(2));    % horizontal distance
    s  = pw(3) - P.d1;                      % height above shoulder
    c3 = (r^2 + s^2 - P.a2^2 - P.d4^2) / (2*P.a2*P.d4);
    if abs(c3) > 1, continue; end           % out of reach
    for elbow = [1 -1]
        q3 = atan2(elbow*sqrt(1 - c3^2), c3);
        q2 = atan2(r, s) - atan2(P.d4*sin(q3), P.a2 + P.d4*cos(q3));
        Rw = (Rz(q1)*Ry(q2+q3))' * R;       % R = Rz(q1) Ry(q2+q3) Rz(q4) Ry(q5) Rz(q6)
        c5 = max(-1, min(1, Rw(3,3)));
        for wrist = [1 -1]
            q5 = wrist * acos(c5);
            if abs(sin(q5)) < 1e-9          % wrist singularity
                q4 = 0;  q6 = atan2(Rw(2,1), Rw(1,1));
            else
                q4 = atan2(wrist*Rw(2,3), wrist*Rw(1,3));
                q6 = atan2(wrist*Rw(3,2), -wrist*Rw(3,1));
            end
            sols(end+1,:) = wrapA([q1 q2 q3 q4 q5 q6]); %#ok<AGROW>
        end
    end
end
end
