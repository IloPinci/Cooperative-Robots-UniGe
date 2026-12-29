classdef ConstrainedVelocityTask < Task
    %ConstrainedVelocityTask: Constrain based on the cooperative velocity calculated
    properties
        robot                    % PandaArm whose end-effector clearance is protected.
        x_dot_bar_target = zeros(6,1)
    end

    methods
        function obj = ConstrainedVelocityTask(robot, taskName)
            %TASKALTITUDE Bind the clearance objective to one arm.
            %
            % Inputs:
            %   robot    - PandaArm controlled by this task.
            %   taskName - Descriptive label used in plots and diagnostics.
            obj.robot = robot;
            obj.taskName = string(taskName);
        end

        function setReference(obj, x_dot_tilde)     % set the velocity calculated
            obj.x_dot_bar_target = x_dot_tilde;
        end

        function updateReference(obj)
            obj.xdotbar = obj.x_dot_bar_target;
        end

        function updateJacobian(obj)
            obj.J = obj.robot.computeObjectJacobian();
        end

        function updateActivation(obj)
            obj.A = eye(6);
        end

    end
end
