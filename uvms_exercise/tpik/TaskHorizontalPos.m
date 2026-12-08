classdef TaskHorizontalPos < Task
    %TASKHORIZONTALPOS Limit the vehicle's tilt relative to world vertical.
    %
    % The task controls the angle between the vehicle z-axis and world vertical.

    properties
        feedbackGain = 0.2        % Proportional tilt-error gain [1/s].
        maxLinearVelocity = 0.2   % Unused; this task does not command linear velocity.
        maxAngularVelocity = 0.2  % Maximum tilt-rate reference [rad/s].
        theta                     % Tilt angle [rad].
        w_rho                     % Rotation vector from world vertical to the vehicle z-axis.
        theta_max = 0.2           % Tilt angle at which activation reaches one [rad].
        delta = 0.1               % Width of the activation transition [rad].
    end

    methods
        function updateReference(obj, robot)
            %UPDATEREFERENCE Compute a tilt-rate reference.
            %
            % Input:
            %   robot - UvmsModel providing the current vehicle orientation.
            %
            % Output:
            %   None. Updates obj.xdotbar with a scalar reference rate for the tilt angle.

            % The rotation vector is expressed in world coordinates.
            obj.w_rho = ReducedVersorLemma([0 0 1]',robot.wTv(1:3,3));
            obj.theta = norm(obj.w_rho);
            obj.xdotbar = Saturate(obj.feedbackGain*((obj.theta_max-obj.delta)-obj.theta), obj.maxAngularVelocity);
        end

        function updateJacobian(obj, robot)
            %UPDATEJACOBIAN Map system velocity to the tilt-angle rate.
            %
            % Input:
            %   robot - UvmsModel providing the vehicle orientation.
            %
            % Output:
            %   None. Updates obj.J, a [1x13] matrix with columns ordered as [seven arm joints, six vehicle velocities].
            
            if (obj.theta ~= 0)
                w_n = obj.w_rho/obj.theta;
                obj.J = w_n'*[zeros(3,numel(robot.q)) zeros(3,3) robot.wTv(1:3,1:3)];
            else
                obj.J = zeros(1, numel(robot.q) + 6);
            end
        end

        function updateActivation(obj, robot)
            %UPDATEACTIVATION Increase activation as the tilt exceeds its tolerance.
            %
            % Input:
            %   robot - UvmsModel (unused; retained for the common Task API).
            %
            % Output:
            %   None. Sets obj.A to a scalar that reaches one at theta_max.
            obj.A = IncreasingBellShapedFunction(obj.theta_max - obj.delta, obj.theta_max, 0, 1, obj.theta);
        end
    end
end

