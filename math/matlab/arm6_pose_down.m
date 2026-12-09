function T = arm6_pose_down(x, y, z)
%ARM6_POSE_DOWN  TCP pose at (x,y,z) with the gripper pointing straight down
%   (same orientation as the home pose: yaw = pi).
T = eye(4);
T(1:3,1:3) = [cos(pi) -sin(pi) 0; sin(pi) cos(pi) 0; 0 0 1] * diag([1 -1 -1]);
T(1:3,4) = [x; y; z];
end
