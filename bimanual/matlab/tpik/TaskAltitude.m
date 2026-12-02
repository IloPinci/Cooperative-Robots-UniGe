classdef TaskAltitude < Task
    %TASKTOOL Six-dimensional Cartesian pose task for one Panda tool.
    %
    % The task is bound to one PandaArm when it is constructed. The arm identifier is retained only to embed the local [6x7] Jacobian in the correct half of the bimanual [6x14] Jacobian.

    properties
        robot                     % PandaArm whose tool pose and Jacobian define this task.
        armID = ""                % "left" or "right"; selects the Jacobian columns in the bimanual control vector.
        feedbackGain = 1           % Proportional gain converting Cartesian error into a velocity reference [1/s].
        maxAngularVelocity = 0.3   % Maximum absolute angular-velocity component [rad/s].
        maxLinearVelocity = 0.3    % Maximum absolute linear-velocity component [m/s].
        h_min = 0.25               % Minimum altitude
        delta = 0.1
    end

    methods
        function obj = TaskAltitude(robot, armID, taskName)
            %TASKTOOL Construct a tool task for one side of the bimanual system.
            %
            % Inputs:
            %   robot    - PandaArm controlled by this task.
            %   armID    - String scalar equal to "left" or "right"; determines whether robot.wJt occupies columns 1:7 or 8:14 of obj.J.
            %   taskName - Descriptive string used in plots and diagnostics.
            if ~isa(robot, 'PandaArm')
                error('TaskTool:InvalidRobot', 'robot must be a PandaArm handle.');
            end
            armID = string(armID);
            if ~isscalar(armID) || ~any(armID == ["left", "right"])
                error('TaskTool:InvalidArmID', 'armID must be either "left" or "right".');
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
            h = obj.robot.wTe(3,4);
            obj.xdotbar = obj.feedbackGain * ((obj.h_min + obj.delta) - h);
            obj.xdotbar = Saturate(obj.xdotbar, obj.maxLinearVelocity);
        end

        function updateJacobian(obj)
            %UPDATEJACOBIAN Embed the selected arm Jacobian in the fourteen-dimensional control space.
            %
            % Output:
            %   None. Updates obj.J with columns ordered as [left arm; right arm].
            % J = [0 0 0 0 0 1] * obj.robot.wJt;   Works only if the min
            % altitude is for the tool
            configuration = [obj.robot.q' 0 0];
            bJe = geometricJacobian(obj.robot.robotModel, configuration, 'panda_link7');
            wRb = obj.robot.wTb(1:3,1:3);
            Ad = [wRb zeros(3);
                   zeros(3) wRb];
            J = [0 0 0 0 0 1] * Ad * bJe(:,1:7);   % Select only the last line
            
            if obj.armID == "left"
                obj.J = [J zeros(1,7)];
            else
                obj.J = [zeros(1,7) J];
            end
        end

        function updateActivation(obj)
            
            obj.A = DecreasingBellShapedFunction(obj.h_min, obj.h_min + obj.delta, 0, 1, obj.robot.wTe(3,4));
        end
    end
end