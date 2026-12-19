% Simscape(TM) Multibody(TM) version: 24.2
% Linked directly to furuta_params.m

% 1. Load parameters from furuta_params.m
furuta_params_analysis;

%%%VariableName:smiData

%============= RigidTransform =============%
smiData.RigidTransform(9).translation = [0.0 0.0 0.0];
smiData.RigidTransform(9).angle = 0.0;
smiData.RigidTransform(9).axis = [0.0 0.0 0.0];
smiData.RigidTransform(9).ID = "";

% Motor to Motor Shaft
smiData.RigidTransform(1).translation = [0 0 11];  % mm
smiData.RigidTransform(1).angle = pi;  % rad
smiData.RigidTransform(1).axis = [1 0 0];
smiData.RigidTransform(1).ID = "B[motor shaft-1:-:ga25-370_gear_motor-1]";

smiData.RigidTransform(2).translation = [0 -14 0];  % mm
smiData.RigidTransform(2).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(2).axis = [-0.57735026918962584 -0.57735026918962573 -0.57735026918962573];
smiData.RigidTransform(2).ID = "F[motor shaft-1:-:ga25-370_gear_motor-1]";

% Motor Shaft to Arm L0
smiData.RigidTransform(3).translation = [0 0 0];  % mm
smiData.RigidTransform(3).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(3).axis = [-0.57735026918962584 -0.57735026918962584 -0.57735026918962584];
smiData.RigidTransform(3).ID = "B[motor shaft-1:-:L0-1]";

smiData.RigidTransform(4).translation = [0 -11 (L0*1000 + 1.5)];  % mm (Linked to L0)
smiData.RigidTransform(4).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(4).axis = [-0.57735026918962562 -0.57735026918962562 0.57735026918962595];
smiData.RigidTransform(4).ID = "F[motor shaft-1:-:L0-1]";

% Arm L0 to Elbow Part1 (Pendulum Pivot at distance L0)
smiData.RigidTransform(5).translation = [0 0 (L0*1000)];  % mm (Linked to L0)
smiData.RigidTransform(5).angle = pi;  % rad
smiData.RigidTransform(5).axis = [1 0 0];
smiData.RigidTransform(5).ID = "B[L0-1:-:Part1-1]";

smiData.RigidTransform(6).translation = [0 -(L0*1000 + 11) 11];  % mm (Linked to L0)
smiData.RigidTransform(6).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(6).axis = [-0.57735026918962584 -0.57735026918962584 -0.57735026918962584];
smiData.RigidTransform(6).ID = "F[L0-1:-:Part1-1]";

% Elbow Part1 to Pendulum L1
smiData.RigidTransform(7).translation = [0 0 (L1*1000)];  % mm (Linked to L1)
smiData.RigidTransform(7).angle = pi;  % rad
smiData.RigidTransform(7).axis = [1 0 0];
smiData.RigidTransform(7).ID = "B[L1-2:-:Part1-1]";

smiData.RigidTransform(8).translation = [0 0 0];  % mm
smiData.RigidTransform(8).angle = pi;  % rad
smiData.RigidTransform(8).axis = [1 0 0];
smiData.RigidTransform(8).ID = "F[L1-2:-:Part1-1]";

% Root Ground
smiData.RigidTransform(9).translation = [0 0 -3];  % mm
smiData.RigidTransform(9).angle = 2.0943951023931833;  % rad
smiData.RigidTransform(9).axis = [-0.57735026918962784 0.57735026918962173 -0.57735026918962784];
smiData.RigidTransform(9).ID = "RootGround[ga25-370_gear_motor-1]";


%============= Solid =============%
smiData.Solid(5).mass = 0.0;
smiData.Solid(5).CoM = [0.0 0.0 0.0];
smiData.Solid(5).MoI = [0.0 0.0 0.0];
smiData.Solid(5).PoI = [0.0 0.0 0.0];
smiData.Solid(5).color = [0.0 0.0 0.0];
smiData.Solid(5).opacity = 0.0;
smiData.Solid(5).ID = "";

% Solid 1: motor shaft (mass/inertia included in Arm L0 -> set to negligible)
smiData.Solid(1).mass = 1e-9;  % kg
smiData.Solid(1).CoM = [0 0 5.5];  % mm
smiData.Solid(1).MoI = [1e-9 1e-9 1e-9];  % kg*mm^2
smiData.Solid(1).PoI = [0 0 0];  % kg*mm^2
smiData.Solid(1).color = [0.79 0.82 0.93];
smiData.Solid(1).opacity = 1;
smiData.Solid(1).ID = "motor shaft*:*Default";

% Solid 2: Part1 Elbow (mass/inertia included in Arm/Pendulum -> set to negligible)
smiData.Solid(2).mass = 1e-9;  % kg
smiData.Solid(2).CoM = [0 -3 8];  % mm
smiData.Solid(2).MoI = [1e-9 1e-9 1e-9];  % kg*mm^2
smiData.Solid(2).PoI = [0 0 0];  % kg*mm^2
smiData.Solid(2).color = [0.79 0.82 0.93];
smiData.Solid(2).opacity = 1;
smiData.Solid(2).ID = "Part1*:*Default";

% Solid 3: Rotary Arm L0 (Linked to m0, l0, J0)
smiData.Solid(3).mass = m0;  % kg
smiData.Solid(3).CoM = [0 0 (L0*1000)];  % mm (at motor axis so no extra m0*l0^2 is added)
smiData.Solid(3).MoI = [J0*1e6, J0*1e6, J0*1e6];  % kg*mm^2
smiData.Solid(3).PoI = [0 0 0];  % kg*mm^2
smiData.Solid(3).color = [0.79 0.82 0.93];
smiData.Solid(3).opacity = 1;
smiData.Solid(3).ID = "L0*:*Default";

% Solid 4: Fixed Motor Base
smiData.Solid(4).mass = 0.025;  % kg
smiData.Solid(4).CoM = [0 25.8 0];  % mm
smiData.Solid(4).MoI = [6.7 1.8 6.7];  % kg*mm^2
smiData.Solid(4).PoI = [0 0 0];  % kg*mm^2
smiData.Solid(4).color = [0.79 0.82 0.93];
smiData.Solid(4).opacity = 1;
smiData.Solid(4).ID = "ga25-370_gear_motor*:*Default";

% Solid 5: Pendulum Link L1 (Linked to m1, l1, J1)
smiData.Solid(5).mass = m1;  % kg
smiData.Solid(5).CoM = [0 0 (L1 - l1)*1000];  % mm (distance l1 from pivot)
smiData.Solid(5).MoI = [J1*1e6, J1*1e6, J1a*1e6];  % kg*mm^2 (about CoM)
smiData.Solid(5).PoI = [0 0 0];  % kg*mm^2
smiData.Solid(5).color = [0.85 0.33 0.10];
smiData.Solid(5).opacity = 1;
smiData.Solid(5).ID = "L1*:*Default";


%============= Joint =============%
smiData.RevoluteJoint(3).Rz.Pos = 0.0;
smiData.RevoluteJoint(3).ID = "";

% Arm Joint (theta0): 90 deg is the initial horizontal home position
smiData.RevoluteJoint(1).Rz.Pos = 90 + rad2deg(theta0_init);  % deg
smiData.RevoluteJoint(1).ID = "[motor shaft-1:-:ga25-370_gear_motor-1]";

% Pendulum Joint (theta1): 90 deg is Upright (0 rad), -90 deg is Downward
smiData.RevoluteJoint(2).Rz.Pos = 90 + rad2deg(theta1_init);  % deg
smiData.RevoluteJoint(2).ID = "[L0-1:-:Part1-1]";

smiData.RevoluteJoint(3).Rz.Pos = 0;  % deg
smiData.RevoluteJoint(3).ID = "[L1-2:-:Part1-1]";