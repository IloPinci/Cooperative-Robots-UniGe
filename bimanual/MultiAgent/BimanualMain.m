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
wTog = [RPYToRotationMatrix(0, 0, 0) [0.6; 0.4; 0.48]; 0 0 0 1];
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

leftPlanner = ActionManager(leftSystem);
leftPlanner.addAction("move_object", leftMoveObjectAction);
leftPlanner.setCurrentAction("move_object");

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

rightPlanner = ActionManager(rightSystem);
rightPlanner.addAction("move_object", rightMoveObjectAction);
rightPlanner.setCurrentAction("move_object");

% Compile smooth-change table
leftActionManager.compileSmoothChange();
rightActionManager.compileSmoothChange();

%% Initialize communication and logging
robotUDP = UDPInterface(realRobot);
logger = SimulationLogger(bimanualSystem, leftGoToObjectAction);

%% Run the closed-loop kinematic simulation
phase = "approach";

tic
for step = 1:bimanualSystem.maxSteps
    % In real-robot mode, replace the simulated configuration with the latest measurements before computing the new reference.
    [q_left, q_right] = robotUDP.receive(bimanualSystem.time);
    if realRobot
        bimanualSystem.leftArm.q = q_left;
        bimanualSystem.rightArm.q = q_right;
        bimanualSystem.updateKinematics();
    end

    t = bimanualSystem.time;

    % Phase changes
    if phase == "approach" && reached(leftArm.wTg, leftArm.wTt) && reached(rightArm.wTg, rightArm.wTt)
        leftArm.captureGrasp();
        rightArm.captureGrasp();
        startTime = t;
        phase = "grasping";
        fprintf('grasping at t = %.2f s\n', t);
    elseif phase == "move" && reached(leftArm.wTog, leftArm.wTo) && reached(rightArm.wTog, rightArm.wTo)
        startTime = t;
        phase = "stopping";
        fprintf('stopping at t = %.2f s\n', t);
    end

    % Smoothing change between actions
    if phase == "grasping"
        doneL = leftActionManager.SmoothActivation(t - startTime, 'go_to_object', 'move_object_costrained');
        doneR = rightActionManager.SmoothActivation(t - startTime, 'go_to_object', 'move_object_costrained');
        if doneL && doneR
            phase = "move";
            fprintf('move at t = %.2f s\n', t);
        end
    elseif phase == "stopping"
        doneL = leftActionManager.SmoothActivation(t - startTime, 'move_object_costrained', 'stop');
        doneR = rightActionManager.SmoothActivation(t - startTime, 'move_object_costrained', 'stop');
        if doneL && doneR
            phase = "done";
            fprintf('done at t = %.2f s\n', t);
        end
    end

    if any(phase == ["move" "stopping"])
        leftAgent.GenerateReference();
        rightAgent.GenerateReference();
        % Update the active tasks and solve their strict-priority hierarchy.
        q_dot_left  = leftPlanner.computeICAT();
        q_dot_right = rightPlanner.computeICAT();
        % Communication between agents
        [x_dot_left, H_left]   = leftAgent.GetData(q_dot_left);
        [x_dot_right, H_right] = rightAgent.GetData(q_dot_right);
        leftAgent.ReadData(x_dot_right, H_right);
        rightAgent.ReadData(x_dot_left, H_left);

        leftConstrainedVelocityTask.setReference(leftAgent.ComputeCoopVelocity());
        rightConstrainedVelocityTask.setReference(rightAgent.ComputeCoopVelocity());
    end

    % Update both arms
    bimanualSystem.step([leftActionManager.computeICAT(); rightActionManager.computeICAT()]);


    % Send either velocity commands to the physical robots or joint positions to PyBullet, then store the completed sample.
    robotUDP.send(bimanualSystem.time, bimanualSystem);
    logger.update(bimanualSystem.time, bimanualSystem.loopCounter);

    if mod(step, round(0.5*1/dt)) == 0
        fprintf('t = %.2f s\n', bimanualSystem.time);
        % fprintf('RG: ');
        % disp(rigidGraspTask.A);
        % fprintf('LT: ');
        % disp(leftToolTask.A);
        if any(phase == ["move" "stopping"])
            [~, l] = CartesianError(leftArm.wTog, leftArm.wTo);
            fprintf('err %.3f | wanted %.3f | left %.3f | right %.3f | agreed %.3f\n', norm(l), ...
                norm(leftAgent.x_dot_bar(4:6)), norm(leftAgent.x_dot_i(4:6)), ...
                norm(leftAgent.x_dot_j(4:6)), norm(leftConstrainedVelocityTask.xdotbar(4:6)));
        end
    end
    SlowdownToRealtime(dt);
end

%% Review results and release communication resources
logger.plotAll();
delete(robotUDP);
end

function ok = reached(goal, pose)
    [angErr, linErr] = CartesianError(goal, pose);
    ok = norm(linErr) < 0.001 && norm(angErr) < 0.01;
end
