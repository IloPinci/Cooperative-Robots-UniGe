classdef TaskJointLimit < Task
    %TASKTOOL Six-dimensional Cartesian pose task for one Panda tool.
    %
    % The task is bound to one PandaArm when it is constructed. The arm identifier is retained only to embed the local [6x7] Jacobian in the correct half of the bimanual [6x14] Jacobian.

    properties
        robot                     % PandaArm whose tool pose and Jacobian define this task.
        armID = ""                % "left" or "right"; selects the Jacobian columns in the bimanual control vector.
        feedbackGain = 1           % Proportional gain converting Cartesian error into a velocity reference [1/s].
        maxAngularVelocity = 0.3    % Maximum absolute linear-velocity component [m/s].

    end

    methods
        function obj = TaskJointLimit(robot, armID, taskName)
            %TASKTOOL Construct a tool task for one side of the bimanual system.
            %
            % Inputs:
            %   robot    - PandaArm controlled by this task.
            %   armID    - String scalar equal to "left" or "right"; determines whether robot.wJt occupies columns 1:7 or 8:14 of obj.J.
            %   taskName - Descriptive string used in plots and diagnostics.
            if ~isa(robot, 'PandaArm')
                error('TaskJointLimit:InvalidRobot', 'robot must be a PandaArm handle.');
            end
            armID = string(armID);
            if ~isscalar(armID) || ~any(armID == ["left", "right"])
                error('TaskJointLimit:InvalidArmID', 'armID must be either "left" or "right".');
            end
            obj.robot = robot;
            obj.armID = armID;
            obj.taskName = string(taskName);
        end

        function updateReference(obj)
            %UPDATEREFERENCE Compute a bounded Cartesian feedback velocity.
            %
            % Output:
            %   None. Updates obj.xdotbar in [angular; linear] order, expressed in the world frame.
            % CartesianError returns geometric errors. The feedback gain converts them into velocity references before angular and linear parts are bounded independently.
            
            command = zeros(7, 1);

            % we want the difference to come into play while it is in the
            % 10% of the whole joint range
            delta = 0.10 * (obj.robot.jlmax - obj.robot.jlmin);

            for i = 1:7
                q_i = obj.robot.q(i);
                q_min_thresh = obj.robot.jlmin(i) + delta(i);
                q_max_thresh = obj.robot.jlmax(i) - delta(i);

                if q_i < q_min_thresh
                    % we push away from the lower limit +
                    command(i) = q_min_thresh - q_i;
    
                elseif q_i > q_max_thresh
                    % we pull away from the upper limit -
                    command(i) = q_max_thresh - q_i;
                end
            end

            obj.xdotbar = Saturate(obj.feedbackGain * command, obj.maxAngularVelocity); 

        end

        function updateJacobian(obj)
            %UPDATEJACOBIAN Embed the selected arm Jacobian in the fourteen-dimensional control space.
            %
            % Output:
            %   None. Updates obj.J with columns ordered as [left arm; right arm].


            if obj.armID == "left"
                obj.J = [eye(7), zeros(7)];
            else
                obj.J = [zeros(7),  eye(7)];
            end
        end

        function updateActivation(obj)
            %UPDATEACTIVATION Keep all six Cartesian components fully active.

            obj.A = zeros(7);
            delta = 0.1 * (obj.robot.jlmax - obj.robot.jlmin);

            for i = 1:7
                q_i = obj.robot.q(i);
                q_min = obj.robot.jlmin(i);
                q_max = obj.robot.jlmax(i);

                a_min = DecreasingBellShapedFunction(q_min, q_min + delta(i), 0, 1, q_i);
                a_max = IncreasingBellShapedFunction(q_max - delta(i), q_max, 0, 1, q_i);

                obj.A(i, i) = max(a_min, a_max);
            end
        end
    end
end
