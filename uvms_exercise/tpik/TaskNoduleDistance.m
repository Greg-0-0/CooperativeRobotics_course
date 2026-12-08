classdef TaskNoduleDistance < Task
    %TASKNODULEDISTANCE Control the vehicle's radial distance from the nodule.
    %
    % The task controls only the distance between the vehicle and its goal
    % position; vehicle orientation is not part of this task.

    properties
        feedbackGain = 0.2        % Proportional distance-error gain [1/s].
        goal_distance = 1.6
        nodule_vector_dist
        nodule_dist
        min_dist = 1.2
        max_dist = 1.8
        delta = 0.05
        tolerance = 0.05
    end

    methods
        function updateReference(obj, robot)
            %UPDATEREFERENCE Compute a distance-rate reference.
            %
            % Input:
            %   robot - UvmsModel with the current vehicle pose and nodule goal position.
            %
            % Output:
            %   None. Updates obj.xdotbar as the desired distance rate.

            obj.nodule_vector_dist = robot.goalPosition - robot.wTv(1:3,4);
            obj.nodule_dist = norm(obj.nodule_vector_dist);

            obj.xdotbar = obj.feedbackGain*(obj.goal_distance - obj.nodule_dist);
        end

        function updateJacobian(obj, robot)
            %UPDATEJACOBIAN Map vehicle translation to the rate of change of distance.
            %
            % Input:
            %   robot - UvmsModel with the current vehicle orientation.
            %
            % Output:
            %   None. Updates obj.J, a [1x13] Jacobian with columns ordered
            %   as [seven arm joints, three vehicle linear velocities, three
            %   vehicle angular velocities].
            if obj.nodule_dist > obj.tolerance
                normalized_vector_dist = obj.nodule_vector_dist / norm(obj.nodule_vector_dist);
                obj.J = normalized_vector_dist'*[zeros(3,7) -robot.wTv(1:3,1:3) zeros(3,3)];
            else
                % Distance has no unique gradient when the vehicle is at the nodule.
                obj.J = [1 0 0]*[zeros(3,7) -robot.wTv(1:3,1:3) zeros(3,3)];
            end

        end

        function updateActivation(obj, robot)
            %UPDATEACTIVATION Activate only outside the allowed distance band.
            %
            % Input:
            %   robot - UvmsModel (unused; retained for the common Task API).
            %
            % Output:
            %   None. Sets obj.A to a scalar activation value.
            if obj.nodule_dist <= obj.goal_distance
                obj.A = DecreasingBellShapedFunction(obj.min_dist, obj.min_dist + obj.delta, 0, 1, obj.nodule_dist);
            else
                obj.A = IncreasingBellShapedFunction(obj.max_dist - obj.delta, obj.max_dist, 0, 1, obj.nodule_dist);
            end
        end
    end
end

