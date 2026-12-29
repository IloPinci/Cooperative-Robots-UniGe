classdef Agent < handle
    % Agent class that manege the policy of cooperation for each agent
    properties
        IdAgent = ""        % Id agent
        robot
        feedbackGain = 1
        maxAngularVelocity = 0.3
        maxLinearVelocity = 0.3
        mu_0 = 0.1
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
            J = obj.robot.computeObjectJacobian();
            x_dot_t = J * y_dot;
            H = J * pinv(J);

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

            z = H_ij * (eye(12) - pinv(C)*C) *[x_dot_cap' x_dot_cap']'; 
            x_dot_tilde = z(1:6);
        end

        function GenerateReference(obj)
            [angularError,linearError] = CartesianError(obj.robot.wTog,obj.robot.wTo);
            obj.x_dot_bar = obj.feedbackGain*[angularError;linearError];
            obj.x_dot_bar(1:3) = Saturate(obj.x_dot_bar(1:3), obj.maxAngularVelocity);
            obj.x_dot_bar(4:6) = Saturate(obj.x_dot_bar(4:6), obj.maxLinearVelocity);
        end
    end
end
