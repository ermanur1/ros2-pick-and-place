function P = arm6_params()
%ARM6_PARAMS  All robot numbers in one place (same as arm_model.py and the URDF).
P.d1 = 0.20;   % ground -> shoulder
P.a2 = 0.25;   % shoulder -> elbow
P.d4 = 0.22;   % elbow -> wrist centre
P.d6 = 0.13;   % wrist centre -> TCP

%        a      alpha     d      theta_offset
P.DH = [ 0     -pi/2    P.d1    0;
         P.a2   0       0      -pi/2;
         0      pi/2    0       pi/2;
         0     -pi/2    P.d4    0;
         0      pi/2    0       0;
         0      0       P.d6    0 ];

P.qmin  = [-pi -1.9 -2.4 -pi -2.1 -pi];
P.qmax  = [ pi  1.9  2.4  pi  2.1  pi];
P.qhome = [0 0.2 1.3 0 pi-1.5 0];

% Pick-and-place task
P.cube = 0.04;  P.standH = 0.10;
P.pickXY  = [0.30 -0.15];
P.placeXY = [0.30  0.15];
P.graspZ  = P.standH + 0.035;   % finger tips stay 5 mm above the stand
P.approach = 0.10;
P.fingerQ = 0.02;   % finger opening used for dynamics (holding the cube)
end
