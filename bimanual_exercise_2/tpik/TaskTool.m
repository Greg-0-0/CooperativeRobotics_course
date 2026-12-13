classdef TaskTool < Task
    %TASKTOOL Six-dimensional Cartesian pose task for one Panda tool.
    %
    % The task is bound to one PandaArm when it is constructed. The arm identifier is retained only to embed the local [6x7] Jacobian in the correct half of the bimanual [6x14] Jacobian.

    properties
        robot                     % PandaArm whose tool pose and Jacobian define this task.
        feedbackGain = 1           % Proportional gain converting Cartesian error into a velocity reference [1/s].
        maxAngularVelocity = 0.3   % Maximum absolute angular-velocity component [rad/s].
        maxLinearVelocity = 0.3    % Maximum absolute linear-velocity component [m/s].
        nonCoopFlag = 0            % Flag to determine whether the task is computing a reference rate for the non coop action.
        tJo                        % Rigid body jacobian to control each tool together with the object grasped.
        xdotbar_o                  % Reference rate computed by the Reference Generator
    end

    methods
        function obj = TaskTool(robot, taskName)
            %TASKTOOL Construct a tool task for one side of the bimanual system.
            %
            % Inputs:
            %   robot    - PandaArm controlled by this task.
            %   armID    - String scalar equal to "left" or "right"; determines whether robot.wJt occupies columns 1:7 or 8:14 of obj.J.
            %   taskName - Descriptive string used in plots and diagnostics.
            if ~isa(robot, 'PandaArm')
                error('TaskTool:InvalidRobot', 'robot must be a PandaArm handle.');
            end
            
            obj.robot = robot;
            obj.taskName = string(taskName);
        end

        function updateReference(obj)
            %UPDATEREFERENCE Compute a bounded Cartesian feedback velocity.
            %
            % Output:
            %   None. Updates obj.xdotbar in [angular; linear] order, expressed in the world frame.
            % CartesianError returns geometric errors. The feedback gain converts them into velocity references before angular and linear parts are bounded independently.
            if obj.nonCoopFlag == 0
                [angularError, linearError] = CartesianError(obj.robot.wTg, obj.robot.wTt);
                obj.robot.orientationError = angularError;
                obj.robot.positionError = linearError;
                obj.xdotbar = obj.feedbackGain*[angularError; linearError];
                obj.xdotbar(1:3) = Saturate(obj.xdotbar(1:3), obj.maxAngularVelocity);
                obj.xdotbar(4:6) = Saturate(obj.xdotbar(4:6), obj.maxLinearVelocity);
            else
                obj.xdotbar = obj.xdotbar_o;
            end
        end

        function updateJacobian(obj)
            %UPDATEJACOBIAN Embed the selected arm Jacobian in the fourteen-dimensional control space.
            %
            % Output:
            %   None. Updates obj.J with columns ordered as [left arm; right arm].
            if obj.nonCoopFlag == 0
                obj.J = obj.robot.wJt;
            else
                obj.J = obj.tJo*obj.robot.wJt;
            end
        end

        function updateActivation(obj)
            %UPDATEACTIVATION Keep all six Cartesian components fully active.
            obj.A = eye(6);
        end

        function updateNonCoopVelData(obj, xdotbar_o, tJo, nonCoopFlag)
            obj.nonCoopFlag = nonCoopFlag;
            obj.xdotbar_o = xdotbar_o;
            obj.tJo = tJo;
        end

        function J = getJacobian(obj)
            J = obj.J;
        end
    end
end
