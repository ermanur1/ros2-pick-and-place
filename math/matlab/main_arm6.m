%% ARM6 in MATLAB - Robotics System Toolbox
% Run section by section (Ctrl+Enter). Needs: Robotics System Toolbox.
% Section 8 also needs ROS Toolbox (optional).
%
% Every section compares OUR hand-derived math (arm6_*.m, DH based) with the
% toolbox, which reads the URDF on its own. If both agree, the math is right.
clear; clc; close all;
P = arm6_params();

%% 1. Load the robot from the URDF
% Create the URDF once in the VM:  xacro arm6.urdf.xacro > arm6.urdf  (or use the copy in this repo)
robot = importrobot(fullfile('..','..','arm6.urdf'));
robot.DataFormat = 'row';
robot.Gravity = [0 0 -9.81];
showdetails(robot)
full = @(q) [q P.fingerQ P.fingerQ];      % the toolbox model also has the 2 finger joints

figure; show(robot, full(P.qhome), 'Frames', 'off'); title('ARM6 at home'); axis equal

%% 2. Forward kinematics
q = deg2rad([30 20 60 -40 70 10]);
T_ours = arm6_fk(q);
T_tbx  = getTransform(robot, full(q), 'tcp');
disp('FK ours:'), disp(T_ours)
fprintf('FK difference vs toolbox: %.2e\n', max(abs(T_ours - T_tbx), [], 'all'));

%% 3. Inverse kinematics
T_goal = arm6_pose_down(P.pickXY(1), P.pickXY(2), P.graspZ);
sols = arm6_ik(T_goal);
fprintf('Closed-form IK: %d solutions\n', size(sols,1));
for k = 1:size(sols,1)
    fprintf('  %8.2f %8.2f %8.2f %8.2f %8.2f %8.2f   err %.1e\n', rad2deg(sols(k,:)), ...
        max(abs(arm6_fk(sols(k,:)) - T_goal), [], 'all'));
end
q_cf = arm6_ik_best(T_goal, P.qhome);

% Toolbox numerical IK (iterative) for comparison
ikSolver = inverseKinematics('RigidBodyTree', robot);
[q_num, info] = ikSolver('tcp', T_goal, [1 1 1 1 1 1], full(P.qhome));
fprintf('Numerical IK status: %s, pose error %.2e\n', info.Status, info.PoseErrorNorm);
disp('closed form [deg]:'), disp(rad2deg(q_cf))
disp('numerical   [deg]:'), disp(rad2deg(q_num(1:6)))

%% 4. Jacobian
J_ours = arm6_jacobian(q);
J_tbx  = geometricJacobian(robot, full(q), 'tcp');   % toolbox order is [w; v]
J_tbx  = J_tbx([4:6 1:3], 1:6);                       % reorder to [v; w]
fprintf('Jacobian difference: %.2e,  det(J) = %.4f\n', max(abs(J_ours - J_tbx), [], 'all'), det(J_ours));

% Singularity demo: stretch the elbow straight (q3 = 0)
qs = P.qhome; qs(3) = 0;
fprintf('det(J) with q3 = 0 (elbow singularity): %.2e\n', det(arm6_jacobian(qs)));

%% 5. Dynamics: mass matrix, gravity, inverse dynamics
M = massMatrix(robot, full(P.qhome));
M6 = M(1:6,1:6);
disp('Mass matrix at home (6x6):'), disp(M6)
fprintf('Symmetric: %d, eigenvalues: %s\n', issymmetric(round(M6,12)), mat2str(eig(M6)',3));
g = gravityTorque(robot, full(P.qhome));
disp('Gravity torques at home [N m]:'), disp(g(1:6))
% (compare with python: python3 04_dynamics.py)

%% 6. Trajectory: pick and place with STRAIGHT-LINE moves
dt = 0.01;
abovePick  = arm6_pose_down(P.pickXY(1),  P.pickXY(2),  P.graspZ + P.approach);
atPick     = arm6_pose_down(P.pickXY(1),  P.pickXY(2),  P.graspZ);
abovePlace = arm6_pose_down(P.placeXY(1), P.placeXY(2), P.graspZ + P.approach);
atPlace    = arm6_pose_down(P.placeXY(1), P.placeXY(2), P.graspZ);

% joint move home -> above pick (quintic polynomial in joint space)
qA = arm6_ik_best(abovePick, P.qhome);
t1 = 0:dt:3;
Q  = quinticpolytraj([P.qhome' qA'], [0 3], t1)';

% straight-line moves (transformtraj interpolates the pose, we solve IK at every sample)
legs = {abovePick, atPick, 2; atPick, abovePick, 2; abovePick, abovePlace, 3; ...
        abovePlace, atPlace, 2; atPlace, abovePlace, 2};
for k = 1:size(legs,1)
    T0 = legs{k,1}; T1 = legs{k,2}; dur = legs{k,3};
    t = 0:dt:dur;
    tau = t/dur;                                   % quintic time scaling
    s   = 10*tau.^3 - 15*tau.^4 + 6*tau.^5;
    sd  = (30*tau.^2 - 60*tau.^3 + 30*tau.^4)/dur;
    sdd = (60*tau - 180*tau.^2 + 120*tau.^3)/dur^2;
    Ts = transformtraj(T0, T1, [0 dur], t, 'TimeScaling', [s; sd; sdd]);
    for i = 2:numel(t)
        Q(end+1,:) = arm6_ik_best(Ts(:,:,i), Q(end,:)); %#ok<SAGROW>
    end
end
qEnd = Q(end,:);
Q = [Q; quinticpolytraj([qEnd' P.qhome'], [0 3], dt:dt:3)'];
time = (0:size(Q,1)-1)*dt;

tcp = zeros(size(Q,1),3);
for i = 1:size(Q,1), Tq = arm6_fk(Q(i,:)); tcp(i,:) = Tq(1:3,4)'; end

figure;
subplot(1,2,1); plot3(tcp(:,1), tcp(:,2), tcp(:,3), 'b', 'LineWidth', 1.5); grid on; axis equal
hold on; plot3(P.pickXY(1), P.pickXY(2), P.graspZ, 'go', P.placeXY(1), P.placeXY(2), P.graspZ, 'ro', 'MarkerSize', 10)
title('TCP path'); xlabel x; ylabel y; zlabel z
subplot(1,2,2); plot(time, Q); grid on; legend('q1','q2','q3','q4','q5','q6'); xlabel('t [s]'); ylabel('rad')
title('Joint angles')

%% 7. Animate
figure;
for i = 1:10:size(Q,1)
    show(robot, full(Q(i,:)), 'PreservePlot', false, 'Frames', 'off', 'FastUpdate', true);
    hold on; plot3(tcp(1:i,1), tcp(1:i,2), tcp(1:i,3), 'b');
    axis([-0.4 0.5 -0.4 0.4 0 0.7]); drawnow;
end

%% 8. (Optional, ROS Toolbox) Send the trajectory to the robot in Gazebo
% MATLAB and the VM must see each other on the network with the same ROS_DOMAIN_ID.
% Start the simulation first:  ros2 launch arm6_gazebo sim.launch.py
sendToGazebo = false;
if sendToGazebo
    node = ros2node('/matlab_arm6');
    pub  = ros2publisher(node, '/arm_controller/joint_trajectory', 'trajectory_msgs/JointTrajectory');
    msg  = ros2message(pub);
    msg.joint_names = {'joint1','joint2','joint3','joint4','joint5','joint6'};
    step = 10;                                       % send every 10th sample (0.1 s)
    k = 0;
    for i = 1+step:step:size(Q,1)                    % first point must be after t = 0
        pt = ros2message('trajectory_msgs/JointTrajectoryPoint');
        pt.positions = Q(i,:);
        sec = time(i);
        pt.time_from_start.sec = int32(floor(sec));
        pt.time_from_start.nanosec = uint32(round((sec - floor(sec))*1e9));
        k = k + 1;
        msg.points(k) = pt;
    end
    send(pub, msg);
    disp('Trajectory sent to /arm_controller/joint_trajectory');
end
