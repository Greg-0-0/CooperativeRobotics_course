classdef TaskVehicleAlignment < Task
    %TASKVEHICLEALIGNMENT Align the vehicle x-axis with the nodule direction.
    %
    % The heading error is measured in the world XY plane from the vehicle
    % x-axis to the direction from the vehicle to the nodule.

    properties
        feedbackGain = 0.2         % Proportional gain [1/s].
        maxAngularVelocity = 0.2   % Maximum absolute world-yaw velocity reference [rad/s].
        theta                     % Signed heading error [rad].
    end

    methods
        function updateReference(obj, robot)
            %UPDATEREFERENCE Build a bounded world-yaw velocity reference.
            %
            % Input:
            %   robot - UvmsModel with current vehicle transform robot.wTv.
            %
            % Output:
            %   None. Updates obj.theta and the desired world-yaw rate.

            noduleDirection = robot.goalPosition - robot.wTv(1:3,4);
            noduleDirection(3) = 0;
            vehicleXAxis = robot.wTv(1:3,1);
            vehicleXAxis(3) = 0;

            signedCrossProduct = vehicleXAxis(1)*noduleDirection(2) - ...
                vehicleXAxis(2)*noduleDirection(1);
            obj.theta = atan2(signedCrossProduct, dot(vehicleXAxis, noduleDirection));
            obj.xdotbar = Saturate(obj.feedbackGain*obj.theta, obj.maxAngularVelocity);
        end

        function updateJacobian(obj, robot)
            %UPDATEJACOBIAN Map vehicle angular velocity to world yaw rate.
            %
            % Input:
            %   robot - UvmsModel providing the current vehicle transform robot.wTv.
            %
            % Output:
            %   None. Updates obj.J, a [1x13] Jacobian for world vertical angular velocity.

            obj.J = [zeros(1,numel(robot.q)) zeros(1,3) robot.wTv(3,1:3)];
        end

        function updateActivation(obj, robot)
            %UPDATEACTIVATION Keep the heading task fully active.
            %
            % Input:
            %   robot - UvmsModel (unused; retained for the common Task API).
            %
            % Output:
            %   None. Sets obj.A to 1.
            obj.A = 1;
        end
    end
end

