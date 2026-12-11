classdef TaskConstrainedVelocity < Task
    %TASKSTOP Zero-joint-velocity task used by the stop-motion action.
    %
    % The identity Jacobian maps the zero reference to both arms' joint
    % velocities, requesting that all fourteen joints stop.

    properties
        robot                    % One PandaArm in the bimanual system.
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
            obj.taskName = string(taskName);
        end

        function updateReference(obj)
            %UPDATEREFERENCE Set the desired velocity of every joint to zero.
            %
            % Output: Updates obj.xdotbar in [left joints; right joints] order [rad/s].
            obj.xdotbar = zeros(7,1);
        end

        function updateJacobian(obj)
            %UPDATEJACOBIAN Map each joint velocity directly to the task space.
            %
            % Output: Sets obj.J to the [14x14] identity matrix.
            obj.J = eye(7);
        end

        function updateActivation(obj)
            %UPDATEACTIVATION Fully activate the fourteen-dimensional task.
            obj.A = eye(7);
        end
    end
end
