function BimanualMain()
%BIMANUALMAIN Assemble and run the two-Panda task-priority simulation.
%Exercise 3.
%
% The control vector is q_dot = [q_dot_left; q_dot_right]. At every sample the active task hierarchy computes this fourteen-dimensional reference, BimanualSim integrates it, UDPInterface sends the resulting state or command, and SimulationLogger stores the signals required for analysis.
%% Make exercise dependencies visible to MATLAB
% if you have issues, clear the paths from Home -> Set Path to avoid
% ambiguities with other scripts
addpath('./tools');
addpath('./icat');
addpath('./tpik');

%% Configure the simulation
dt = 0.005;
endTime = 20;
realRobot = false;

% Each PandaArm loads the common mechanical model from panda.mat. The two instances differ only through their fixed world-to-base transforms.
wTbLeft = eye(4);
theta = pi;
wTbRight = ...
[cos(theta) -sin(theta) 0  1.06;
 sin(theta) cos(theta)  0 -0.01;
     0          0       1   0;
     0          0       0   1];
leftArm = PandaArm(wTbLeft);
rightArm = PandaArm(wTbRight);
bimanualSystem = BimanualSim(dt, leftArm, rightArm, endTime);

%% Define the object and individual tool goals
objectPosition = [0.5; 0; 0.59];
objectOrientation = RPYToRotationMatrix(0, 0, 0);

% These initial tool goals are offset from the object center to give the two arms distinct grasp poses.
psi = deg2rad(30);
toolGoalPositionRightArm = [0.56; 0; 0.59];
toolGoalPositionLeftArm =  [0.44; 0; 0.59];
initialToolRotationLeftArm = leftArm.wTt(1:3,1:3);
initialToolRotationRightArm = rightArm.wTt(1:3,1:3);
leftArm.setGoal(objectPosition, objectOrientation, toolGoalPositionLeftArm, initialToolRotationLeftArm*RPYToRotationMatrix(0, psi, 0));
rightArm.setGoal(objectPosition, objectOrientation, toolGoalPositionRightArm, initialToolRotationRightArm*RPYToRotationMatrix(0, psi, 0));

% The object goal is used after the initial approach to define the cooperative transport goal.
wTog = [RPYToRotationMatrix(0, 0, 0) [0.60; 0.40; 0.48]; 0 0 0 1];
leftArm.setObjectGoal(wTog);
rightArm.setObjectGoal(wTog);

%% Define named actions as strict-priority task stacks
minimumManipulability = 0.06;
manipulabilityActivationThreshold = 0.07;
leftManipulabilityTask = TaskManipulability(leftArm, "left manipulability", minimumManipulability, manipulabilityActivationThreshold);
rightManipulabilityTask = TaskManipulability(rightArm, "right manipulability", minimumManipulability, manipulabilityActivationThreshold);
leftToolTask = TaskTool(leftArm, "left tool");
rightToolTask = TaskTool(rightArm, "right tool");
leftEEMinAltTask = TaskMiniEEAltitude(leftArm, "left EE minimum altitude");
rightEEMinAltTask = TaskMiniEEAltitude(rightArm, "right EE minimum altitude");
leftJointLimitsTask = TaskJointLimits(leftArm, "left joint limits");
rightJointLimitsTask = TaskJointLimits(rightArm, "right joint limits");
constrainedLeftToolVel = TaskConstrainedVelocity(leftArm, "constrained left tool velocity");
constrainedRightToolVel = TaskConstrainedVelocity(rightArm, "constrained right tool velocity");
stopLeftArmTask = TaskStop(leftArm, "stop-motion of left arm");
stopRightArmTask = TaskStop(rightArm, "stop-motion of right arm");


goToObjectLeftArmTasks = { leftJointLimitsTask, leftEEMinAltTask, leftManipulabilityTask, leftToolTask};
goToObjectRightArmTasks = { rightJointLimitsTask, rightEEMinAltTask, rightManipulabilityTask, rightToolTask};

moveObjectLeftArmNonCoopTasks = { leftJointLimitsTask, leftEEMinAltTask, leftManipulabilityTask, leftToolTask };
moveObjectRightArmNonCoopTasks = { rightJointLimitsTask, rightEEMinAltTask, rightManipulabilityTask, rightToolTask };

moveObjectLeftArmCoopTasks = { constrainedLeftToolVel, leftJointLimitsTask, leftEEMinAltTask, leftManipulabilityTask, leftToolTask };
moveObjectRightArmCoopTasks = { constrainedRightToolVel, rightJointLimitsTask, rightEEMinAltTask, rightManipulabilityTask, rightToolTask };

stopLeftArmTasks = { leftEEMinAltTask, stopLeftArmTask};
stopRightArmTasks = { rightEEMinAltTask, stopRightArmTask};


leftArmUnifiedTaskList = { constrainedLeftToolVel, leftJointLimitsTask, leftEEMinAltTask, leftManipulabilityTask, ...
                          leftToolTask, stopLeftArmTask };
rightArmUnifiedTaskList = { constrainedRightToolVel, rightJointLimitsTask, rightEEMinAltTask, rightManipulabilityTask, ...
                           rightToolTask, stopRightArmTask };


actionManagerLeftArmCoop = ActionManagerLeftArmCoop(bimanualSystem);
actionManagerRightArmCoop = ActionManagerRightArmCoop(bimanualSystem);
actionManagerLeftArmNonCoop = ActionManagerLeftArmNonCoop(bimanualSystem);
actionManagerRightArmNonCoop = ActionManagerRightArmNonCoop(bimanualSystem);

actionManagerLeftArmCoop.addUnifyingTaskList(leftArmUnifiedTaskList);
actionManagerRightArmCoop.addUnifyingTaskList(rightArmUnifiedTaskList);

actionManagerLeftArmCoop.addAction("go to object", goToObjectLeftArmTasks);
actionManagerLeftArmCoop.addAction("move the object with cooperative velocities", moveObjectLeftArmCoopTasks);
actionManagerLeftArmCoop.addAction("stop the motion", stopLeftArmTasks);
actionManagerLeftArmCoop.setCurrentAction("go to object");

actionManagerRightArmCoop.addAction("go to object", goToObjectRightArmTasks);
actionManagerRightArmCoop.addAction("move the object with cooperative velocities", moveObjectRightArmCoopTasks);
actionManagerRightArmCoop.addAction("stop the motion", stopRightArmTasks);
actionManagerRightArmCoop.setCurrentAction("go to object");

actionManagerLeftArmNonCoop.addAction("move the object with non cooperative velocities", moveObjectLeftArmNonCoopTasks);
actionManagerLeftArmNonCoop.setCurrentAction("move the object with non cooperative velocities");

actionManagerRightArmNonCoop.addAction("move the object with non cooperative velocities", moveObjectRightArmNonCoopTasks);
actionManagerRightArmNonCoop.setCurrentAction("move the object with non cooperative velocities");

%% Initialize communication and logging
robotUDP = UDPInterface(realRobot);
logger = SimulationLogger(bimanualSystem, goToObjectLeftArmTasks, goToObjectRightArmTasks);

%% Run the closed-loop kinematic simulation
endFirstAction = 0; % Reaching tool grasping positions.
endSecondAction = 0; % Computing non cooperative velocities using the Reference Generator.
mu_0 = 0.01; % Zero weight to compute cooperative velocites

tic
for step = 1:bimanualSystem.maxSteps
    % In real-robot mode, replace the simulated configuration with the latest measurements before computing the new reference.
    [q_left, q_right] = robotUDP.receive(bimanualSystem.time);
    if realRobot
        bimanualSystem.leftArm.q = q_left;
        bimanualSystem.rightArm.q = q_right;
        bimanualSystem.updateKinematics();
    end

    % Computing linear and angular errors of tool with respect to goal position to change action.
    [angErrorLeftArm, linErrorLeftArm] = CartesianError(leftArm.wTg, leftArm.wTt);
    [angErrorRightArm, linErrorRightArm] = CartesianError(rightArm.wTg, rightArm.wTt);

    % Checking execution phase and triggering corresponding action.
    if endFirstAction == 0 && endSecondAction == 0
        if norm(linErrorLeftArm) < 0.05 && norm(linErrorRightArm) < 0.05 && ...
            norm(angErrorLeftArm) < deg2rad(1) && norm(angErrorRightArm) < deg2rad(1)
            endFirstAction = 1;

            % Capture each grasp transform after the tools have reached the object.
            ltTo = leftArm.wTt \ leftArm.wTo;
            rtTo = rightArm.wTt \ rightArm.wTo;

            % Updating manipulators goal.
            leftArm_wTg = leftArm.wTog / ltTo; % wTog*inv(tTo) = wTog*oTt = wTt(new goal position for the tool)
            rightArm_wTg = rightArm.wTog / rtTo;

            leftArm.setGoal(wTog(1:3,4),wTog(1:3,1:3),leftArm_wTg(1:3,4),leftArm_wTg(1:3,1:3));
            rightArm.setGoal(wTog(1:3,4),wTog(1:3,1:3),rightArm_wTg(1:3,4),rightArm_wTg(1:3,1:3));
            fprintf('End first action: grasp transforms captured; cooperative transport begins.\n');
        end
    elseif endFirstAction == 1 && endSecondAction == 0
        if norm(linErrorLeftArm) < 0.05 && norm(linErrorRightArm) < 0.05 && ...
            norm(angErrorLeftArm) < deg2rad(1) && norm(angErrorRightArm) < deg2rad(1)
            endSecondAction = 1;
            fprintf('End second action: goal reached; stop task activated.\n');
        end
        % Computing desired object velocities for both tools considered separately.
        xdotbar_obj_lt = ReferenceGenerator(leftArm.wTt, ltTo, leftArm.wTog);
        xdotbar_obj_rt = ReferenceGenerator(rightArm.wTt, rtTo, rightArm.wTog);

        % Computing Rigid Body Jacobians from tools to object center.
        ltBo = [eye(3) zeros(3,3);
                -skew(leftArm.wTt(1:3,1:3)*ltTo(1:3,4)) eye(3)];
        rtBo = [eye(3) zeros(3,3);
                -skew(rightArm.wTt(1:3,1:3)*rtTo(1:3,4)) eye(3)];
        
        % Updating reference rate and jacobian for each tool task.
        leftToolTask.updateNonCoopVelData(xdotbar_obj_lt, ltBo, 1);
        rightToolTask.updateNonCoopVelData(xdotbar_obj_rt, rtBo, 1);

        % Computing the y_dot of the non cooperative velocities.
        q_dot_left_arm = actionManagerLeftArmNonCoop.computeICAT();
        q_dot_right_arm = actionManagerRightArmNonCoop.computeICAT();

        % Computing non cooperative velocities. They are not applied (no step call),
        %  but they are used to compute cooperative ones.
        ltJw = leftToolTask.getJacobian();
        rtJw = rightToolTask.getJacobian();
        xdot_lt = ltJw * q_dot_left_arm;
        xdot_rt = rtJw * q_dot_right_arm;

        % Cooperative velocities obtained through weighted sum.
        % 1. Computing H matrices.
        [ltJwpinv p] = RegPseudoInverse(ltJw, 1e-4, 0.01);
        [rtJwpinv p] = RegPseudoInverse(rtJw, 1e-4, 0.01);
        ltH = ltJw * ltJwpinv;
        rtH = rtJw * rtJwpinv;
        % 2. Computing weights.
        mu_lt = mu_0 + norm(xdotbar_obj_lt-xdot_lt)^2;
        mu_rt = mu_0 + norm(xdotbar_obj_rt-xdot_rt)^2;
        % 3. Cooperative velocities.
        xdotcap = (1/(mu_lt+mu_rt)) * ((mu_lt * xdot_lt) + (mu_rt * xdot_rt));

        % Computing feasible cooperative velocities.
        % 1. Computing Cartesian Constraint matrix C and matrix to span feasible velocities space.
        C = [ltH -rtH];
        lrtH = [ltH zeros(6,6); zeros(6,6) rtH];
        % 2. Feasible cooperative velocities.
        xtildedot = lrtH * (eye(12) - RegPseudoInverse(C, 1e-4, 0.01)*C) * [xdotcap; xdotcap];
        xtildedot_lt = xtildedot(1:6);
        xtildedot_rt = xtildedot(7:12);
        
        % Updating cooperative velocities and rigid body jacobian for Constrained Velocity task.
        constrainedLeftToolVel.updateCoopVelData(xtildedot_lt,ltBo);
        constrainedRightToolVel.updateCoopVelData(xtildedot_rt,rtBo);
    end

    % Computing the y_dot.
    q_dot_left_arm = actionManagerLeftArmCoop.computeICAT(endFirstAction, endSecondAction);
    q_dot_right_arm = actionManagerRightArmCoop.computeICAT(endFirstAction, endSecondAction);

    q_dot = [q_dot_left_arm; q_dot_right_arm];

    % Integrate both arms and refresh their transforms and Jacobians.
    bimanualSystem.step(q_dot);

    % Send either velocity commands to the physical robots or joint positions to PyBullet, then store the completed sample.
    robotUDP.send(bimanualSystem.time, bimanualSystem);
    logger.update(bimanualSystem.time, bimanualSystem.loopCounter);

    if mod(step, round(1/dt)) == 0
        fprintf('t = %.2f s\n', bimanualSystem.time);
    end

    SlowdownToRealtime(dt);
end

%% Review results and release communication resources
logger.plotAll();
delete(robotUDP);
end
