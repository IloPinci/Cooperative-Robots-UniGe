classdef TaskMinAltitude < Task
    %TASKTOOL Six-dimensional Cartesian pose task for one Panda tool.
    %
    % The task is bound to one PandaArm when it is constructed. The arm identifier is retained only to embed the local [6x7] Jacobian in the correct half of the bimanual [6x14] Jacobian.

    properties
        robot                     % PandaArm whose tool pose and Jacobian define this task.
        armID = ""                % "left" or "right"; selects the Jacobian columns in the bimanual control vector.
        feedbackGain = 1           % Proportional gain converting Cartesian error into a velocity reference [1/s].
        maxLinearVelocity = 0.3    % Maximum absolute linear-velocity component [m/s].

        min_alt = 0.15
        alt_delta = 0.025
    end

    methods
        function obj = TaskMinAltitude(robot, armID, taskName)
            %TASKTOOL Construct a tool task for one side of the bimanual system.
            %
            % Inputs:
            %   robot    - PandaArm controlled by this task.
            %   armID    - String scalar equal to "left" or "right"; determines whether robot.wJt occupies columns 1:7 or 8:14 of obj.J.
            %   taskName - Descriptive string used in plots and diagnostics.
            if ~isa(robot, 'PandaArm')
                error('TaskMinAlt:InvalidRobot', 'robot must be a PandaArm handle.');
            end
            armID = string(armID);
            if ~isscalar(armID) || ~any(armID == ["left", "right"])
                error('TaskMinAlt:InvalidArmID', 'armID must be either "left" or "right".');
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
            
            % the document says ee but for me it doesn't make sense so here
            % is if it was for the tool

            %current_alt = obj.robot.wTt(3, 4) - obj.robot.wTb(3, 4);
            current_alt = obj.robot.wTe(3, 4) - obj.robot.wTb(3, 4);


            linear_error = (obj.min_alt + obj.alt_delta) - current_alt;

            obj.xdotbar = Saturate(obj.feedbackGain* linear_error, obj.maxLinearVelocity); 

        end

        function updateJacobian(obj)
            %UPDATEJACOBIAN Embed the selected arm Jacobian in the fourteen-dimensional control space.
            %
            % Output:
            %   None. Updates obj.J with columns ordered as [left arm; right arm].
            
            % we want to control only the z altitude

            %z_jacobian = obj.robot.wJt(6, :);
            z_jacobian = obj.robot.wJe(6, :);


            if obj.armID == "left"
                obj.J = [z_jacobian, zeros(1,7)];
            else
                obj.J = [zeros(1,7),  z_jacobian];
            end
        end

        function updateActivation(obj)
            %UPDATEACTIVATION Keep all six Cartesian components fully active.

            % because the base of an arm can be on the table while the
            % world frame can be under

            %current_alt = obj.robot.wTt(3, 4) - obj.robot.wTb(3, 4);
            current_alt = obj.robot.wTe(3, 4) - obj.robot.wTb(3, 4);

            obj.A = DecreasingBellShapedFunction( ...
                        obj.min_alt, ...
                        obj.min_alt + obj.alt_delta, ...
                        0, ...
                        1, ...
                        current_alt);
        end
    end
end
