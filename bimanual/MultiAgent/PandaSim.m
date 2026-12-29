classdef PandaSim < handle
    %BIMANUALSIM Fixed-step kinematic simulator for two Panda manipulators.
    %
    % The simulator integrates the fourteen joint velocities with an explicit Euler step and then refreshes the forward and differential kinematics stored in both PandaArm objects.

    properties
        PandaArm     % PandaArm representing the manipulator.
        dt           % Positive integration time step [s].
        time        % Current simulation time [s].
        maxSteps    % Number of integration steps required to reach endTime.
        loopCounter % Number of completed integration steps.
    end

    methods
        function obj = PandaSim(dt, Arm, endTime)
            %BIMANUALSIM Construct a fixed-step simulator.
            %
            % Inputs:
            %   dt       - Positive integration time step [s].
            %   Arm      - PandaArm used as the manipulator.
            %   endTime  - Requested simulation duration [s].
            %
            % Output:
            %   obj - Initialized PandaSim handle object.
            obj.dt = dt;
            obj.PandaArm = Arm;
            obj.time = 0;
            obj.loopCounter = 0;
            obj.maxSteps = ceil(endTime/dt);
            obj.updateKinematics();
        end

        function step(obj, q_dot)
            %STEP Integrate both manipulators by one sample.
            %
            % Input:
            %   q_dot - [7x1] joint velocity vector [rad/s].
            %
            % Output:
            %   None. Updates PandaArm object, their kinematics, obj.time and obj.loopCounter.
            q_dot = q_dot(:);
            if numel(q_dot) ~= 7
                error('BimanualSim:InvalidJointVelocity', 'q_dot must contain seven velocities');
            end

            obj.PandaArm.q_dot = q_dot;
            obj.PandaArm.q = obj.PandaArm.q + obj.PandaArm.q_dot*obj.dt;
            obj.updateKinematics();

            obj.time = obj.time + obj.dt;
            obj.loopCounter = obj.loopCounter + 1;
        end

        function updateKinematics(obj)
            %UPDATEKINEMATICS Recompute forward and differential kinematics for both arms.
            %
            % Input/output:
            %   None. Updates the transforms and Jacobians stored in obj.leftArm and obj.rightArm.
            obj.PandaArm.updateTransform();
            obj.PandaArm.updateJacobian();
        end
    end
end
