    %% ROBUST UVMS TASK-PRIORITY EXERCISE
%Exercise 1.
% This script assembles the main blocks of the control architecture:
%
%   task definitions -> ActionManager/iCAT -> kinematic simulator -> Unity
%
% At every iteration, the Kinematic Control Layer computes the system velocity ydot = [q_dot; v_nu].
% UvmsSim integrates this reference directly; in a real robot, a Dynamic Control Layer would track the same reference.
%
% Run this script with the current MATLAB folder set to the template root so that the relative paths below resolve consistently.

%% Make exercise dependencies visible to MATLAB
addpath('./tools');
addpath('./icat');
addpath('./robust_robot');
addpath('./tpik');
clc; clear; close all;

%% Configure and initialize the simulation
% dt is both the integration step and the nominal controller sample time.
dt       = 0.005;
endTime  = 75;

% UvmsModel owns state and kinematics; UvmsSim updates that shared handle.
robotModel = UvmsModel();
sim = UvmsSim(dt, robotModel, endTime);

% Unity is used only as viewer/sensor endpoint; it is not the simulator.
unity = UnityInterface("127.0.0.1");

%% Define tasks, action membership and priority order
% The action cells identify tasks active in each phase. Since a unified list is set below, its order defines strict priority.

task_min_altitude = TaskMinAltitude();
task_min_altitude.name = "min alt";
task_move_horizontal = TaskMoveHorizontal();
task_vehicle_pos = TaskVehiclePosition();
task_attitude_control = TaskAttitudeControl();
task_attitude_control.name = "att ctrl";

% First Action (vehicle reaches goal position)
safe_navigation = {task_min_altitude, task_move_horizontal, task_vehicle_pos, task_attitude_control};

task_strict_move_horizontal = TaskStrictMoveHorizontal(); % Keeps the vehicle z-axis vertical with full tilt-task activation.
task_vehicle_alignment = TaskVehicleAlignment();
task_nodule_distance = TaskNoduleDistance();

% Second Action (vehicle adjusts its orientation and position for manipulation phase)
pose_adjustment = {task_min_altitude, task_strict_move_horizontal, task_vehicle_alignment, ...
                    task_nodule_distance, task_vehicle_pos};

task_alt_control = TaskAltitudeControl();
task_alt_control.name = "alt ctrl";

% Third Action (vehicle descends towards the seabed)
landing = {task_alt_control, task_strict_move_horizontal, task_vehicle_alignment, ...
            task_nodule_distance, task_vehicle_pos};

task_stop = TaskStop();
task_tool = TaskTool();

% Fourth action: move the tool to the nodule while holding the vehicle stationary.
fixed_based_manipulation = {task_stop, task_tool};


unified_task_list = {task_stop, task_min_altitude, task_alt_control, task_strict_move_horizontal, task_move_horizontal, task_vehicle_alignment, ...
                    task_nodule_distance, task_move_horizontal, task_vehicle_pos, task_tool, task_attitude_control};

% Register the action memberships and the unified priority list.
actionManager = ActionManager(robotModel);

actionManager.addAction("safe navigation", safe_navigation);
actionManager.addAction("pose adjustment", pose_adjustment);
actionManager.addAction("landing", landing);
actionManager.addAction("fixed based manipulation", fixed_based_manipulation);
actionManager.addUnifyingTaskList(unified_task_list);
actionManager.setCurrentAction("safe navigation");

% The logger monitors every task in the unified list.
task_set = unified_task_list;


%% Set desired poses
% Positions are in metres and orientations are [roll pitch yaw] in radians. Both poses are expressed in the inertial/world frame.
w_arm_goal_position = [12.2025, 37.3748, -39.8860]';
w_arm_goal_orientation = [0, pi, pi/2];
w_vehicle_goal_position = [10.5, 37.5, -38]';
w_vehicle_goal_orientation = [0, -0.06, 0.5];

% Store the goals as homogeneous transforms in the shared model.
robotModel.setGoal(w_arm_goal_position, w_arm_goal_orientation, w_vehicle_goal_position, w_vehicle_goal_orientation);

% Preallocate one column for the initial state plus all integration steps.
logger = SimulationLogger(ceil(endTime/dt)+1, robotModel, task_set);

%% Run the closed-loop kinematic simulation
tic

endFirstAction = 0;
endSecondAction = 0;
endThirdAction = 0;
timePassedFromTransition = 0;

for step = 1:sim.maxSteps
    % Read the newest sensor sample. If none is available, the interface keeps the previous altitude value.
    robotModel.altitude = unity.receiveAltitude(robotModel);

    % Update every task and solve the current strict-priority hierarchy.
    [v_nu, q_dot] = actionManager.computeICAT(robotModel,endFirstAction,endSecondAction, endThirdAction, timePassedFromTransition);

    % Integrate arm and vehicle velocities, then refresh all transforms.
    sim.step(v_nu, q_dot);

    % Send the state after integration so the viewer displays the new sample.
    unity.send(robotModel);

    % Store state, task references and activations at the current sample.
    logger.update(sim.time, sim.loopCounter);

    % Print a compact status update approximately once per simulated second.
    if mod(sim.loopCounter, round(1 / sim.dt)) == 0
        fprintf('t = %.2f s\n', sim.time);
        fprintf('alt = %.2f m\n', robotModel.altitude);
        fprintf('position error = %.2f m \n', norm(positionError));
        fprintf('Projection of norm of z axis over x and y directions: %.2f m\n', task_move_horizontal.proj_norm);
        fprintf('Distance vehicle nodule: %.2f m\n', task_nodule_distance.nodule_dist);
    end

    % Keep the simulation synchronized with Unity's slower sensor update rate.
    SlowdownToRealtime(dt);

    if endFirstAction == 0 & endSecondAction == 0 & endThirdAction == 0
        positionError = robotModel.wTv(1:3,4) - w_vehicle_goal_position;
        if norm(positionError) < 0.5
            endFirstAction = 1;
        end
    elseif endFirstAction == 1 & endSecondAction == 0 & endThirdAction == 0
        timePassedFromTransition = timePassedFromTransition + dt;
        if task_nodule_distance.nodule_dist >= task_nodule_distance.min_dist && ...
            task_nodule_distance.nodule_dist <= task_nodule_distance.max_dist && ...
            abs(rad2deg(task_vehicle_alignment.theta)) < 1.0
            endSecondAction = 1;
            timePassedFromTransition = 0;
        end
    elseif endFirstAction == 1 & endSecondAction == 1 & endThirdAction == 0
        timePassedFromTransition = timePassedFromTransition + dt;
        if robotModel.altitude < 0.05 %0.01
            endThirdAction = 1;
            timePassedFromTransition = 0;
        end
    else
        timePassedFromTransition = timePassedFromTransition + dt;
    end
end

%% Review results and release communication resources
logger.plotAll();

% Explicit deletion closes UDP sockets before the script terminates.
delete(unity);
