classdef TaskJointLimits < Task
    %TASKJOINTLIMITS Joint-limit avoidance task for one Panda arm.
    %
    % The task activates only near a joint limit and requests joint-space
    % velocities back toward the safe range.

    properties
        robot                     % PandaArm whose joint limits are protected.
        feedbackGain = 1          % Proportional gain converting joint error into velocity [1/s].
        margin = deg2rad(5)       % Distance from a joint limit at which recovery begins [rad].
        q_half
    end

    methods
        function obj = TaskJointLimits(robot, taskName)
            %TASKJOINTLIMITS Construct a joint-limit avoidance task for one arm.
            %
            % Inputs:
            %   robot    - PandaArm controlled by this task.
            %   armID    - String scalar equal to "left" or "right".
            %   taskName - Descriptive string used in plots and diagnostics.
            if ~isa(robot, 'PandaArm')
                error('TaskJointLimitsAlternative:InvalidRobot', 'robot must be a PandaArm handle.');
            end
            
            obj.robot = robot;
            obj.taskName = string(taskName);
            obj.q_half = (obj.robot.jlmin(:) + obj.robot.jlmax(:))/2;
        end

        function updateReference(obj)
            %UPDATEREFERENCE Request recovery only inside a joint's safety margin.
            %
            q = obj.robot.q(:);
            safeMin = obj.robot.jlmin(:) + 2*obj.margin;
            safeMax = obj.robot.jlmax(:) - 2*obj.margin;
            obj.xdotbar = zeros(7,1);

            nearLower = q < obj.q_half;
            nearUpper = q > obj.q_half;
            obj.xdotbar(nearLower) = obj.feedbackGain*(safeMin(nearLower) - q(nearLower));
            obj.xdotbar(nearUpper) = obj.feedbackGain*(safeMax(nearUpper) - q(nearUpper));
            obj.xdotbar = min(max(obj.xdotbar, -obj.robot.q_dot_max(:)), obj.robot.q_dot_max(:));
        end

        function updateJacobian(obj)
            %UPDATEJACOBIAN Map bimanual joint velocities to this arm's joint rates.
            % The result selects this arm's seven joint-rate components.
            obj.J = eye(7);
        end

        function updateActivation(obj)
            %UPDATEACTIVATION Fade in avoidance only near either joint limit.
            q = obj.robot.q(:);
            qmin = obj.robot.jlmin(:);
            qmax = obj.robot.jlmax(:);
            activation = zeros(7,1);
            for i = 1:numel(q)
                lowerActivation = DecreasingBellShapedFunction( ...
                    qmin(i) + obj.margin, qmin(i) + 2*obj.margin, 0, 1, q(i));
                upperActivation = IncreasingBellShapedFunction( ...
                    qmax(i) - 2*obj.margin, qmax(i) - obj.margin, 0, 1, q(i));
                activation(i) = max(lowerActivation, upperActivation);
            end
            obj.A = diag(activation);
        end
    end
end
