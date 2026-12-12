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

actionManagerLeftArmCoop = ActionManagerLeftArmCoop(bimanualSystem);
actionManagerRightArmCoop = ActionManagerRightArmCoop(bimanualSystem);
actionManagerLeftArmNonCoop = ActionManagerLeftArmNonCoop(bimanualSystem);
actionManagerRightArmNonCoop = ActionManagerRightArmNonCoop(bimanualSystem);


actionManagerLeftArmCoop.addAction("go to object", goToObjectLeftArmTasks);
actionManagerLeftArmCoop.addAction("move the object with non cooperative velocities", moveObjectLeftArmNonCoopTasks);
actionManagerLeftArmCoop.addAction("move the object with cooperative velocities", moveObjectLeftArmCoopTasks);
actionManagerLeftArmCoop.addAction("stop the motion", stopLeftArmTasks);
actionManagerLeftArmCoop.setCurrentAction("go to object");

actionManagerRightArmCoop.addAction("go to object", goToObjectRightArmTasks);
actionManagerRightArmCoop.addAction("move the object with non cooperative velocities", moveObjectRightArmNonCoopTasks);
actionManagerRightArmCoop.addAction("move the object with cooperative velocities", moveObjectRightArmCoopTasks);
actionManagerRightArmCoop.addAction("stop the motion", stopRightArmTasks);
actionManagerRightArmCoop.setCurrentAction("go to object");

%% Initialize communication and logging
robotUDP = UDPInterface(realRobot);
logger = SimulationLogger(bimanualSystem, goToObjectLeftArmTasks, goToObjectRightArmTasks);

%% Run the closed-loop kinematic simulation
endFirstAction = 0;
endSecondAction = 0;

tic
for step = 1:bimanualSystem.maxSteps
    % In real-robot mode, replace the simulated configuration with the latest measurements before computing the new reference.
    [q_left, q_right] = robotUDP.receive(bimanualSystem.time);
    if realRobot
        bimanualSystem.leftArm.q = q_left;
        bimanualSystem.rightArm.q = q_right;
        bimanualSystem.updateKinematics();
    end

    xdotbar_obj_a = ReferenceGenerator(leftArm.wTt, leftArm.wTo);
    xdotbar_obj_b = ReferenceGenerator(rightArm.wTt, rightArm.wTo);

    % Update the active tasks and solve their strict-priority hierarchy.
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

    %{
    positionErrorLeftArm = leftArm.wTt(1:3,4) - leftArm.wTg(1:3,4);
    positionErrorRighttArm = rightArm.wTt(1:3,4) - rightArm.wTg(1:3,4);
    orientationErrorLeftArm = RotationMatrixToRPY(leftArm.wTt(1:3,1:3)'*leftArm.wTg(1:3,1:3));
    orientationErrorRightArm = RotationMatrixToRPY(rightArm.wTt(1:3,1:3)'*rightArm.wTg(1:3,1:3));

    if endFirstAction == 0
        if norm(positionErrorLeftArm) < 0.05 && norm(positionErrorRighttArm) < 0.05 && ...
             norm(orientationErrorLeftArm) < deg2rad(1) && norm(orientationErrorRightArm) < deg2rad(1)
            endFirstAction = 1;

            % Computing transforms of center object wrt arms' tools to build Rigid Body Jacobian
            bimanualRigidConstraintTask.computeObjectToolFrme();

            % Updating goals
            ltTo = leftArm.wTt \ leftArm.wTo; % inv(wTt)*wTo = tTw*wTo = tTo
            rtTo = rightArm.wTt \ rightArm.wTo;

            leftArm_wTg = leftArm.wTog / ltTo; % wTog*inv(tTo) = wTog*oTt = wTt(new goal position for the tool)
            rightArm_wTg = rightArm.wTog / rtTo;

            leftArm.setGoal(wTog(1:3,4),wTog(1:3,1:3),leftArm_wTg(1:3,4),leftArm_wTg(1:3,1:3));
            rightArm.setGoal(wTog(1:3,4),wTog(1:3,1:3),rightArm_wTg(1:3,4),rightArm_wTg(1:3,1:3));
            fprintf('End first action.\n');
        end
    elseif endSecondAction == 0
        if norm(positionErrorLeftArm) < 0.02 && norm(positionErrorRighttArm) < 0.02 && ...
            norm(orientationErrorLeftArm) < deg2rad(2) && norm(orientationErrorRightArm) < deg2rad(2)
            endSecondAction = 1;
            fprintf('End second action.\n');
        end
    end
    %}

    SlowdownToRealtime(dt);
end

%% Review results and release communication resources
logger.plotAll();
delete(robotUDP);
end
