classdef TaskConstrainedVelocity < Task
    %TASKSTOP Zero-joint-velocity task used by the stop-motion action.
    %
    % The identity Jacobian maps the zero reference to both arms' joint
    % velocities, requesting that all fourteen joints stop.

    properties
        robot                    % One PandaArm in the bimanual system.
        feedbackGain = 1           % Proportional gain converting Cartesian error into a velocity reference [1/s].
        maxAngularVelocity = 0.3   % Maximum absolute angular-velocity component [rad/s].
        maxLinearVelocity = 0.3    % Maximum absolute linear-velocity component [m/s].
        tJo                        % Rigid body jacobian to control each tool together with the object grasped.
        xtildedot                  % Reference rate computed by the Reference Generator
    end

    methods
        function obj = TaskConstrainedVelocity(robot, taskName)
            %TASKSTOP Construct the two-arm task used in the stop-motion action.
            %
            % Inputs:
            %   leftRobot  - Left PandaArm.
            %   rightRobot - Right PandaArm.
            %   taskName - Descriptive string used in plots and diagnostics.
            if ~isa(robot, 'PandaArm')
                error('TaskStop:InvalidRobot', 'robot must be a PandaArm handle.');
            end
            obj.robot = robot;
            obj.tJo = eye(6);           % Initialization, since the task runs before the correct value from the main loop is provided.
            obj.xtildedot = zeros(6,1); % Valid zero reference until the cooperative velocity is computed.
            obj.taskName = string(taskName);
        end

        function updateReference(obj)
            %UPDATEREFERENCE Compute a bounded Cartesian feedback velocity.
            %
            % Output:
            %   None. Updates obj.xdotbar in [angular; linear] order, expressed in the world frame.
            % CartesianError returns geometric errors. The feedback gain converts them into velocity references before angular and linear parts are bounded independently.
            obj.xdotbar = obj.xtildedot;
        end

        function updateJacobian(obj)
            %UPDATEJACOBIAN Embed the selected arm Jacobian in the fourteen-dimensional control space.
            %
            % Output:
            %   None. Updates obj.J with columns ordered as [left arm; right arm].
            obj.J = obj.tJo*obj.robot.wJt;
        end

        function updateActivation(obj)
            %UPDATEACTIVATION Keep all six Cartesian components fully active.
            obj.A = eye(6);
        end

        function updateCoopVelData(obj, xtildedot, tJo)
            obj.xtildedot = xtildedot;
            obj.tJo = tJo;
        end
    end
end
