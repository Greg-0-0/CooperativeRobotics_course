classdef TaskMoveHorizontal < Task
    %TASKMOVEHORIZONTAL Keep the vehicle's z axis aligned with world vertical.
    %
    % The two task components constrain vehicle tilt while leaving yaw free.

    properties
        feedbackGain = 0.2        % Proportional tilt-error gain [1/s].
        maxAngularVelocity = 0.2  % Unused angular-velocity limit; saturation is currently disabled [rad/s].
        maxLinearVelocity = 0.2   % Unused; this task does not command linear velocity.
        proj_norm
        delta = 0.05
        max_proj_norm = 0.2
    end

    methods
        function updateReference(obj, robot)
            %UPDATEREFERENCE Compute rates for the vehicle z-axis projections.
            %
            % Input:
            %   robot - UvmsModel providing the current vehicle orientation.
            %
            % Output:
            %   None. Updates the desired rates of the vehicle z-axis projections onto world x and y.

            % The vehicle z-axis projections onto world x and y measure tilt.
            obj.xdotbar = -obj.feedbackGain*[robot.wTv(1,3); robot.wTv(2,3)];
            obj.proj_norm = norm([robot.wTv(1,3); robot.wTv(2,3)]);
            % Saturation is currently disabled.
            %obj.xdotbar = Saturate(obj.xdotbar, obj.maxAngularVelocity);
        end

        function updateJacobian(obj, robot)
            %UPDATEJACOBIAN Map system velocity to the two tilt rates.
            %
            % Input:
            %   robot - UvmsModel providing the current vehicle orientation.
            %
            % Output:
            %   None. Updates obj.J, a [2x13] task Jacobian.

            % Vehicle angular velocity changes the world-frame tilt projections.
            J_1 = [zeros(1,10) -robot.wTv(1,2) robot.wTv(1,1) 0];
            J_2 = [zeros(1,10) -robot.wTv(2,2) robot.wTv(2,1) 0];

            % Concatenate according to ydot = [q_dot; v_nu].
            obj.J = [J_1; J_2];
        end

        function updateActivation(obj, robot)
            %UPDATEACTIVATION Activate the tilt constraint as its error grows.
            %
            % Input:
            %   robot - UvmsModel (unused; retained for the common Task API).
            %
            % Output:
            %   None. Sets obj.A to a scaled [2x2] identity matrix.
            obj.A = eye(2)*IncreasingBellShapedFunction(obj.max_proj_norm - obj.delta, obj.max_proj_norm, 0, 1, obj.proj_norm);
        end
    end
end

