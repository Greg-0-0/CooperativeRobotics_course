classdef TaskMinAltitude < Task
    %TASKMINALTITUDE Keep the vehicle above a minimum altitude.
    %
    % The task drives toward v_height_min + delta and fades out as that target is reached.

    properties
        feedbackGain = 0.2        % Proportional altitude-error gain [1/s].
        maxLinearVelocity = 0.2   % Reserved velocity limit; saturation is currently disabled.
        v_height
        v_height_min = 1.0;
        delta = 0.5               % Activation transition width [m].
    end

    methods
        function updateReference(obj, robot)
            %UPDATEREFERENCE Compute the desired vertical velocity from altitude error.
            %
            % Input:
            %   robot - UvmsModel containing the current altitude measurement.
            %
            % Output:
            %   None. Updates obj.xdotbar with the desired world-vertical velocity.
            obj.v_height = robot.altitude;

            if ~isscalar(obj.v_height) || ~isfinite(obj.v_height)
                % No velocity reference is generated until altitude is finite.
                obj.xdotbar = 0;
                return
            end
            
            obj.xdotbar = obj.feedbackGain*((obj.v_height_min + obj.delta) - obj.v_height);
            %obj.xdotbar = Saturate(obj.xdotbar, obj.maxLinearVelocity);
        end

        function updateJacobian(obj, robot)
            %UPDATEJACOBIAN Map vehicle translation to world-vertical velocity.
            %
            % Input:
            %   robot - UvmsModel providing the vehicle orientation.
            %
            % Output:
            %   None. Updates obj.J, a [1x13] row mapping system velocity to world-vertical velocity.
            
            if ~isscalar(obj.v_height) || ~isfinite(obj.v_height)
                % No altitude rate can be computed without a finite measurement.
                obj.J = zeros(1, numel(robot.q) + 6);
            elseif obj.v_height < (obj.v_height_min + obj.delta)
                obj.J = [zeros(1,numel(robot.q)) robot.wTv(3,1) robot.wTv(3,2) robot.wTv(3,3) zeros(1,3)];
            else
                obj.J = zeros(1, numel(robot.q) + 6);
            end
        end

        function updateActivation(obj, robot)
            %UPDATEACTIVATION Fade out altitude correction near the target.
            %
            % Input:
            %   robot - UvmsModel (unused; retained for the common Task API).
            %
            % Output:
            %   None. Updates obj.A, a [1x1] altitude activation.
            if ~isscalar(obj.v_height) || ~isfinite(obj.v_height)
                % Keep the task inactive until altitude is available.
                obj.A = 0;
            else
                obj.A = DecreasingBellShapedFunction(obj.v_height_min, obj.v_height_min + obj.delta, 0, 1, obj.v_height);
            end
        end
    end
end
