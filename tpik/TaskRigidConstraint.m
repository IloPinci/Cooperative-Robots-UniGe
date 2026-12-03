classdef TaskRigidConstraint < Task
    %TASKTOOL Six-dimensional Cartesian pose task for one Panda tool.
    %
    % The task is bound to one PandaArm when it is constructed. The arm identifier is retained only to embed the local [6x7] Jacobian in the correct half of the bimanual [6x14] Jacobian.

    properties
        leftArm
        rightArm

        feedbackGain = 1           % Proportional gain converting Cartesian error into a velocity reference [1/s].
        maxAngularVelocity = 0.3   % Maximum absolute angular-velocity component [rad/s].
        maxLinearVelocity = 0.3    % Maximum absolute linear-velocity component [m/s].
    end

    methods
        function obj = TaskRigidConstraint(leftArm, rightArm, taskName)
            obj.leftArm = leftArm;
            obj.rightArm = rightArm;
            obj.taskName = string(taskName);
        end

        function updateReference(obj)
            %UPDATEREFERENCE Compute a bounded Cartesian feedback velocity.
            %
            % Output:
            %   None. Updates obj.xdotbar in [angular; linear] order, expressed in the world frame.
            % CartesianError returns geometric errors. The feedback gain converts them into velocity references before angular and linear parts are bounded independently.
            
            if isempty(obj.leftArm) || isempty(obj.rightArm)
                error('TaskRigidConstraint:MissingArm', ...
                    'Both leftArm and rightArm must be assigned.');
            end

            % we want the difference between where the two arms think that
            % the origin of the object should be
            [angularError, linearError] = CartesianError(obj.rightArm.wTo, obj.leftArm.wTo);

            obj.xdotbar = obj.feedbackGain*[angularError; linearError];

            obj.xdotbar(1:3) = Saturate(obj.xdotbar(1:3), obj.maxAngularVelocity);
            obj.xdotbar(4:6) = Saturate(obj.xdotbar(4:6), obj.maxLinearVelocity);
        end

        function updateJacobian(obj)
            %UPDATEJACOBIAN Embed the selected arm Jacobian in the fourteen-dimensional control space.
            %
            % Output:
            %   None. Updates obj.J with columns ordered as [left arm; right arm].

            obj.J = [obj.leftArm.wJo, -obj.rightArm.wJo];

        end

        function updateActivation(obj)
            %UPDATEACTIVATION Keep all six Cartesian components fully active.
            obj.A = eye(6);
        end
    end
end
