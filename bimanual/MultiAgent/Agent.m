classdef Agent < handle
    %TASK Abstract interface for one objective in the bimanual iCAT hierarchy.
    %
    % Every concrete task computes a reference rate xdotbar, a Jacobian J and an activation matrix A satisfying xdot = J*q_dot. For the bimanual system, q_dot is ordered as [left arm; right arm].

    properties
        IdAgent = ""        % Id agent
        robot
        feedbackGain = 3
        maxAngularVelocity = 0.2
        maxLinearVelocity = 0.2
        mu_0 = 0.2
        x_dot_bar           % Reference trajectory
        x_dot_i             % x_dot_t of this agent              
        x_dot_j             % x_dot_t of the other agent
        H_i                 % Motion matrix for this agent
        H_j                 % Motion matrix for the other agent
    end

    methods
        function obj = Agent(robot, IdAgent)
            obj.robot = robot;
            obj.IdAgent = string(IdAgent);
        end

        function [x_dot_t, H] = GetData(obj, y_dot)     % Reconstitutes the values for the other agent 
            x_dot_t = obj.robot.J * y_dot;
            H = obj.robot.J * pinv(obj.robot.J);

            obj.x_dot_i = x_dot_t;
            obj.H_i = H;
        end

        function ReadData(obj, x_dot_t, H)              % Read the values of the other agent
            obj.x_dot_j = x_dot_t;
            obj.H_j = H;
        end

        function [x_dot_tilde] = ComputeCoopVelocity(obj)
            mu_i = obj.mu_0 + norm(obj.x_dot_bar - obj.x_dot_i);
            mu_j = obj.mu_0 + norm(obj.x_dot_bar - obj.x_dot_j);
            x_dot_cap = (mu_i*obj.x_dot_i + mu_j*obj.x_dot_j)/(mu_i+mu_j);

            H_ij = [obj.H_i zeros(6);
                    zeros(6) obj.H_j];

            C = [obj.H_i -obj.H_j];

            x_dot_tilde = H_ij*(eye(6)*pinv(C)*C)*[x_dot_cap' x_dot_cap']'; 

        end

        function GenerateReference(obj)
            [angularError,linearError] = CartesianError(obj.robot.wTog,obj.robot.wTo);
            obj.x_dot_bar = obj.feedbackGain*[angularError;linearError];
            obj.x_dot_bar(1:3) = Saturate(obj.x_dot_bar(1:3), obj.maxAngularVelocity);
            obj.x_dot_bar(4:6) = Saturate(obj.x_dot_bar(4:6), obj.maxLinearVelocity);
        end
    end
end
