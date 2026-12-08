classdef TaskStop < Task
    %TASKSTOP Hold the vehicle stationary while allowing arm motion.
    %
    % The task constrains all six components of the vehicle twist to zero.

    properties
        
    end

    methods
        function updateReference(obj, robot)
            %UPDATEREFERENCE Set the desired vehicle twist to zero.
            %
            % Input:
            %   robot - UvmsModel (unused; retained for the common Task API).
            %
            % Output:
            %   None. Sets obj.xdotbar to a zero six-vector.

            obj.xdotbar = zeros(6,1);
        end

        function updateJacobian(obj, robot)
            %UPDATEJACOBIAN Select the six vehicle-twist components.
            %
            % Input:
            %   robot - UvmsModel providing the arm degree count.
            %
            % Output:
            %   None. Updates obj.J, a [6x13] vehicle-twist Jacobian.

            obj.J = [zeros(6,numel(robot.q)) eye(6)];
        end

        function updateActivation(obj, robot)
            %UPDATEACTIVATION Keep the vehicle-stop constraint fully active.
            %
            % Input:
            %   robot - UvmsModel (unused; retained for the common Task API).
            %
            % Output:
            %   None. Sets obj.A to the [6x6] identity matrix.
            obj.A = eye(6);
        end
    end
end

