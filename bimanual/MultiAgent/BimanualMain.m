function BimanualMain()
%BIMANUALMAIN Assemble and run the two-Panda task-priority simulation.
%
% The control vector is q_dot = [q_dot_left; q_dot_right]. At every sample the active task hierarchy computes this fourteen-dimensional reference, BimanualSim integrates it, UDPInterface sends the resulting state or command, and SimulationLogger stores the signals required for analysis.
%% Make exercise dependencies visible to MATLAB
% if you have issues, clear the paths from Home -> Set Path to avoid
% ambiguities with other scripts
addpath('./tools');
addpath('./icat');
addpath('./tpik');

%% Configure the simulation
dt = 0.005;
endTime = 20;
realRobot = false;

% Each PandaArm loads the common mechanical model from panda.mat. The two instances differ only through their fixed world-to-base transforms.
wTbLeft = eye(4);
wTbRight = [RPYToRotationMatrix(0,0,pi),[1.06;-0.01;0];0 0 0 1];
leftArm = PandaArm(wTbLeft);
rightArm = PandaArm(wTbRight);

% Systems
leftSystem = PandaSim(dt, leftArm, endTime);
rightSystem = PandaSim(dt, rightArm, endTime);
bimanualSystem = BimanualSim(dt, leftArm, rightArm, endTime);

%% Define the object and individual tool goals
objectPosition = [0.5; 0; 0.59];
objectOrientation = RPYToRotationMatrix(0, 0, 0);
objectLength = 0.12;

leftGoalPosition = objectPosition + objectOrientation*[-objectLength/2;0;0];
rightGoalPosition = objectPosition + objectOrientation*[objectLength/2;0;0];

graspRotation = RPYToRotationMatrix(0,deg2rad(30),0);
leftGoalOrientation = leftArm.wTt(1:3,1:3)*graspRotation;
rightGoalOrientation = rightArm.wTt(1:3,1:3)*graspRotation;

leftArm.setGoal(objectPosition,objectOrientation,leftGoalPosition,leftGoalOrientation);
rightArm.setGoal(objectPosition,objectOrientation,rightGoalPosition,rightGoalOrientation);

% The cooperative-motion object goal is stored now for tasks introduced in the following exercise phases.
wTog = [RPYToRotationMatrix(0, 0, 0) [0.65; -0.35; 0.28]; 0 0 0 1];
leftArm.setObjectGoal(wTog);
rightArm.setObjectGoal(wTog);

%% Define tasks
leftJointLimitsTask = TaskJointLimits(leftArm, "left joint limits");
rightJointLimitsTask = TaskJointLimits(rightArm, "right joint limits");

leftAltitudeTask = TaskAltitude(leftArm, "left altitude");
rightAltitudeTask = TaskAltitude(rightArm, "right altitude");

minimumManipulability = 0.06;
manipulabilityActivationThreshold = 0.07;
leftManipulabilityTask = TaskManipulability(leftArm, ... 
    "left manipulability", minimumManipulability, manipulabilityActivationThreshold);
rightManipulabilityTask = TaskManipulability(rightArm, ...
    "right manipulability", minimumManipulability, manipulabilityActivationThreshold);

leftToolTask = TaskTool(leftArm, "left tool");
rightToolTask = TaskTool(rightArm, "right tool");

leftConstrainedVelocityTask = ConstrainedVelocityTask(leftArm, "left const vel");
rightConstrainedVelocityTask = ConstrainedVelocityTask(rightArm, "right const vel");

% rigidGraspTask = TaskRigidGrasp(leftArm, rightArm, "rigid grasp");
leftObjectMotionTask = TaskObjectMotion(leftArm, "object motion");
rightObjectMotionTask = TaskObjectMotion(rightArm, "object motion");

%%  Actions
% Left agent
leftGoToObjectAction = {leftJointLimitsTask,leftAltitudeTask,leftManipulabilityTask,leftToolTask};
leftMoveObjectAction = {leftJointLimitsTask, leftAltitudeTask, leftManipulabilityTask, leftObjectMotionTask};
leftMoveObjectCostrainedAction = {leftConstrainedVelocityTask, leftJointLimitsTask, leftAltitudeTask, leftManipulabilityTask, leftObjectMotionTask};
leftStopAction = {leftAltitudeTask};

leftUnifiedList = {leftConstrainedVelocityTask, leftJointLimitsTask, leftAltitudeTask, leftManipulabilityTask, leftToolTask, leftObjectMotionTask};

leftActionManager = ActionManager(leftSystem);
leftActionManager.addAction("go_to_object", leftGoToObjectAction);
leftActionManager.addAction("move_object", leftMoveObjectAction);
leftActionManager.addAction("move_object_costrained", leftMoveObjectCostrainedAction);
leftActionManager.addAction("stop", leftStopAction);
leftActionManager.addAction("unified_list", leftUnifiedList)
leftActionManager.setCurrentAction("go_to_object");

leftAgent = Agent(leftArm, "left");

% Right agent
rightGoToObjectAction = {rightJointLimitsTask,rightAltitudeTask,rightManipulabilityTask,rightToolTask};
rightMoveObjectAction = {rightJointLimitsTask, rightAltitudeTask, rightManipulabilityTask, rightObjectMotionTask};
rightMoveObjectCostrainedAction = {rightConstrainedVelocityTask, rightJointLimitsTask, rightAltitudeTask, rightManipulabilityTask, rightObjectMotionTask};
rightStopAction = {rightAltitudeTask};

rightUnifiedList = {rightConstrainedVelocityTask, rightJointLimitsTask, rightAltitudeTask, rightManipulabilityTask, rightToolTask, rightObjectMotionTask};

rightActionManager = ActionManager(rightSystem);
rightActionManager.addAction("go_to_object", rightGoToObjectAction);
rightActionManager.addAction("move_object", rightMoveObjectAction);
rightActionManager.addAction("move_object_costrained", rightMoveObjectCostrainedAction);
rightActionManager.addAction("stop", rightStopAction);
rightActionManager.addAction("unified_list", rightUnifiedList)
rightActionManager.setCurrentAction("go_to_object");

rightAgent = Agent(rightArm, "right");

% Compile smooth-change table
leftActionManager.compileSmoothChange();
rightActionManager.compileSmoothChange();

%% Initialize communication and logging
robotUDP = UDPInterface(realRobot);
logger = SimulationLogger(bimanualSystem, leftGoToObjectAction);

%% Run the closed-loop kinematic simulation
graspCaptured = false;
missionComplete = false;
changingAction = false;
positionTolerance = 0.001;  % [m]
orientationTolerance = 0.01; % [rad]
tic
for step = 1:bimanualSystem.maxSteps
    % In real-robot mode, replace the simulated configuration with the latest measurements before computing the new reference.
    [q_left, q_right] = robotUDP.receive(bimanualSystem.time);
    if realRobot
        bimanualSystem.leftArm.q = q_left;
        bimanualSystem.rightArm.q = q_right;
        bimanualSystem.updateKinematics();
    end

    % Update the active tasks and solve their strict-priority hierarchy.
    q_dot_left = leftActionManager.computeICAT();
    q_dot_right = rightActionManager.computeICAT();

    % Integrate both arms and refresh their transforms and Jacobians.
    leftSystem.step(q_dot_left);
    rightSystem.step(q_dot_right);

    % Capture both fixed grasp transforms once the actual tool poses have arrived.
    if ~graspCaptured
        [leftAngularError,leftLinearError] = CartesianError(leftArm.wTg,leftArm.wTt);
        [rightAngularError,rightLinearError] = CartesianError(rightArm.wTg,rightArm.wTt);

        % Check if the goal is reached
        if norm(leftLinearError) < positionTolerance && norm(rightLinearError) < positionTolerance ...
                && norm(leftAngularError) < orientationTolerance && norm(rightAngularError) < orientationTolerance && ~changingAction
            leftArm.captureGrasp();
            rightArm.captureGrasp();
            changingAction = true;
            startTime = bimanualSystem.time;
        end

        % Manage the smooth changing
        if changingAction
            Done = actionManager.SmoothActivation(bimanualSystem.time - startTime, 'go_to_object', 'move_object');
            if Done
                changingAction = false;
                graspCaptured = true;
                actionManager.setCurrentAction("move_object");
                fprintf('Grasp geometry captured at t = %.2f s\n',bimanualSystem.time);
            end
        end

        bimanualSystem.step([q_dot_left' q_dot_right']');

    elseif ~missionComplete
        % Stop once both arms inferred object poses have reached the goal.
        [leftAngularError,leftLinearError] = CartesianError(leftArm.wTog,leftArm.wTo);
        [rightAngularError,rightLinearError] = CartesianError(rightArm.wTog,rightArm.wTo);

        % Check if the goal is reached
        if norm(leftLinearError) < positionTolerance && norm(rightLinearError) < positionTolerance ...
                && norm(leftAngularError) < orientationTolerance && norm(rightAngularError) < orientationTolerance && ~changingAction
            changingAction = true;
            startTime = bimanualSystem.time;
        end

        % Manage the smooth changing
        if changingAction
            Done = actionManager.SmoothActivation(bimanualSystem.time - startTime, 'move_object', 'stop');
            if Done
                changingAction = false;
                disp("Smooth changing done");
                actionManager.setCurrentAction("stop");
                missionComplete = true;
                fprintf('Object goal reached; stopping at t = %.2f s\n',bimanualSystem.time);
            end
        end

        % Communication between agents
        [x_dot_left, H_left] = leftAgent(q_dot_left);
        [x_dot_right, H_right] = rightAgent(q_dot_right);
        leftAgent.ReadData(x_dot_right, H_right);
        rightAgent.ReadData(x_dot_left, H_left);

        % Compute the cooperative velocity
        [x_dot_cap_left] = leftAgent.ComputeCoopVelocity();
        [x_dot_cap_right] = rightAgent.ComputeCoopVelocity();
        
        leftConstrainedVelocityTask.setReference(x_dot_cap_left);
        rightConstrainedVelocityTask.setReference(x_dot_cap_right);

        % Change action with the constrained velocity on top
        leftActionManager.setCurrentAction("move_object_costrained");
        rightActionManager.setCurrentAction("move_object_costrained");
        
        [q_dot_coop_left] = leftActionManager.computeICAT();
        [q_dot_coop_right] = rightActionManager.computeICAT();

        bimanualSystem.step([q_dot_coop_left' q_dot_coop_right']');

        % Change action without the constrained velocity on top
        leftActionManager.setCurrentAction("move_object");
        rightActionManager.setCurrentAction("move_object");
    end

    % Send either velocity commands to the physical robots or joint positions to PyBullet, then store the completed sample.
    robotUDP.send(bimanualSystem.time, bimanualSystem);
    logger.update(bimanualSystem.time, bimanualSystem.loopCounter);

    if mod(step, round(0.5*1/dt)) == 0
        fprintf('t = %.2f s\n', bimanualSystem.time);
        % fprintf('RG: ');
        % disp(rigidGraspTask.A);
        % fprintf('LT: ');
        % disp(leftToolTask.A);
    end
    SlowdownToRealtime(dt);
end

%% Review results and release communication resources
logger.plotAll();
delete(robotUDP);
end
