classdef TaskVehiclePosition < Task
    %TASKVEHICLEPOSITION Three-dimensional vehicle position task.
    %
    % The task drives the vehicle position in the world frame toward its goal.
    % Vehicle orientation is not part of this task.

    properties
        feedbackGain = 0.2        % Proportional position-error gain [1/s].
        maxLinearVelocity = 0.2   % Reserved velocity limit; saturation is currently disabled [m/s].
    end

    methods
        function updateReference(obj, robot)
            %UPDATEREFERENCE Compute the desired world-frame position velocity.
            %
            % Input:
            %   robot - UvmsModel with current vehicle pose robot.wTv and desired pose robot.wTgv.
            %
            % Output:
            %   None. Updates obj.xdotbar as the desired world-frame vehicle
            %   position velocity.

            obj.xdotbar = obj.feedbackGain*(robot.wTgv(1:3,4) - robot.wTv(1:3,4));

            % Optional velocity saturation is currently disabled.
            %obj.xdotbar = Saturate(obj.xdotbar, obj.maxLinearVelocity);
        end

        function updateJacobian(obj, robot)
            %UPDATEJACOBIAN Map vehicle body-frame translation to world position velocity.
            %
            % Input:
            %   robot - UvmsModel with the current vehicle pose robot.wTv.
            %
            % Output:
            %   None. Updates obj.J, a [3x13] matrix with columns ordered
            %   as [seven arm joints, three vehicle linear velocities, three
            %   vehicle angular velocities].
            obj.J = [zeros(3,7) robot.wTv(1:3,1:3) zeros(3,3)];

        end

        function updateActivation(obj, robot)
            %UPDATEACTIVATION Keep all three position components active.
            %
            % Input:
            %   robot - UvmsModel (unused; retained for the common Task API).
            %
            % Output:
            %   None. Sets obj.A to the [3x3] identity matrix.
            %#ok<INUSD>
            obj.A = eye(3);
        end
    end
end

