classdef TaskAttitudeControl < Task
    %TASKATTITUDECONTROL Generate an angular-velocity reference from orientation error.

    properties
        maxAngularVelocity = 0.2  % Reserved angular-velocity limit; saturation is currently disabled [rad/s].
        feedbackGain = 0.2        % Proportional orientation-error gain [1/s].
        threshold_ = 0.01;
    end

    methods
        function updateReference(obj, robot)
            %UPDATEREFERENCE Compute a world-frame angular-velocity reference.
            %
            % Input:
            %   robot - UvmsModel with current vehicle orientation robot.wTv and goal orientation robot.wRgv.
            %
            % Output:
            %   None. Updates obj.xdotbar, a three-component angular-velocity reference in world coordinates.
            goal_orientation = robot.wRgv;
            err = (1/2)* (cross(robot.wTv(1:3,1),goal_orientation(:,1)) + ...
                          cross(robot.wTv(1:3,2),goal_orientation(:,2)) + ...
                          cross(robot.wTv(1:3,3),goal_orientation(:,3)) );
            obj.xdotbar = obj.feedbackGain*(-err);
            %obj.xdotbar = Saturate(obj.xdotbar, obj.maxAngularVelocity);
        end

        function updateJacobian(obj, robot)
            %UPDATEJACOBIAN Map vehicle angular velocity to world angular velocity.
            %
            % Input:
            %   robot - UvmsModel providing the vehicle orientation.
            %
            % Output:
            %   None. Updates obj.J, a [3x13] matrix with columns ordered as [seven arm joints, six vehicle velocities].
            
            obj.J = [zeros(3,10) robot.wTv(1:3,1:3)];
        end

        function updateActivation(obj, robot)
            %UPDATEACTIVATION Disable orientation control once the goal is reached.
            %
            % Input:
            %   robot - UvmsModel providing the current and goal orientations.
            %
            % Output:
            %   None. Sets obj.A to the [3x3] identity matrix outside the goal tolerance.
            goal_orientation = robot.wRgv;
            err = (1/2)* (cross(robot.wTv(1:3,1), goal_orientation(:,1)) + ...
                          cross(robot.wTv(1:3,2), goal_orientation(:,2)) + ...
                          cross(robot.wTv(1:3,3), goal_orientation(:,3)));
            if norm(err) < obj.threshold_
                obj.A = zeros(3);
            else
                obj.A = eye(3);
            end
        end
    end
end
