function BimanualMain()
%BIMANUALMAIN Assemble and run the two-Panda task-priority simulation.
%
% The control vector is q_dot = [q_dot_left; q_dot_right]. At every sample the active task hierarchy computes this fourteen-dimensional reference, BimanualSim integrates it, UDPInterface sends the resulting state or command, and SimulationLogger stores the signals required for analysis.
%% Make exercise dependencies visible to MATLAB
% if you have issues, clear the paths from Home -> Set Path to avoid
% ambiguities with other scripts
clc;
clear all;
close all;

addpath('./tools');
addpath('./icat');
addpath('./tpik');

%% Configure the simulation
dt = 0.005;
endTime = 20;
realRobot = false;

action_switch_flag = 0;

% Each PandaArm loads the common mechanical model from panda.mat. The two instances differ only through their fixed world-to-base transforms.
wTbLeft = eye(4);
wTbRight = [RPYToRotationMatrix(0, 0, pi), [1.06; -0.01; 0];
            0, 0, 0,                                    1];

leftArm = PandaArm(wTbLeft);
rightArm = PandaArm(wTbRight);

bimanualSystem = BimanualSim(dt, leftArm, rightArm, endTime);

%% Define the object and individual tool goals
objectPosition = [0.5; 0; 0.59];
objectOrientation = RPYToRotationMatrix(0, 0, 0);
wTo_initial = [objectOrientation, objectPosition; 0, 0, 0, 1];
object_length = 0.12;


leftArmGoalPosition = [objectPosition(1) - object_length/2; objectPosition(2); objectPosition(3)];
rightArmGoalPosition = [objectPosition(1) + object_length/2; objectPosition(2); objectPosition(3)];

leftArmGoalOrientation = leftArm.wTt(1:3, 1:3) * RPYToRotationMatrix(0, deg2rad(30), 0);
rightArmGoalOrientation = rightArm.wTt(1:3, 1:3) * RPYToRotationMatrix(0, deg2rad(30), 0);


% derive distinct left and right tool goals from the object pose and the desired grasp transforms.
leftArm.setGoal(objectPosition, objectOrientation, leftArmGoalPosition, leftArmGoalOrientation);
rightArm.setGoal(objectPosition, objectOrientation, rightArmGoalPosition, rightArmGoalOrientation);

% The cooperative-motion object goal is stored now for tasks introduced in the following exercise phases.
wTog = [RPYToRotationMatrix(0, 0, 0) [0.65; -0.35; 0.28]; 0 0 0 1];
leftArm.setObjectGoal(wTog);
rightArm.setObjectGoal(wTog);

%% Define named actions as strict-priority task stacks
minimumManipulability = 0.06;
manipulabilityActivationThreshold = 0.07;

leftManipulabilityTask = TaskManipulability(leftArm, "left", "left manipulability", minimumManipulability, manipulabilityActivationThreshold);
rightManipulabilityTask = TaskManipulability(rightArm, "right", "right manipulability", minimumManipulability, manipulabilityActivationThreshold);

leftToolTask = TaskTool(leftArm, "left", "left tool");
rightToolTask = TaskTool(rightArm, "right", "right tool");

leftMinAlt = TaskMinAltitude(leftArm, "left", "left min altitude");
rightMinAlt = TaskMinAltitude(rightArm, "right", "right min altitude");

leftJointLimit = TaskJointLimit(leftArm, "left", "left joint limits");
rightJointLimit = TaskJointLimit(rightArm, "right", "right joint limits");

leftSetZero = TaskSetZeroVel(leftArm, "left", "left set zero");
rightSetZero = TaskSetZeroVel(rightArm, "right", "right set zero");

rigidGraspTask = TaskRigidConstraint(leftArm, rightArm, "rigid grasp");

% since the ridgid task is higher priority than this one if we move only
% the left arm the right one will have to follow
cooperativeTask = TaskCooperativeMovement(leftArm, "left", "move object");


goToObjectTasks =    {leftMinAlt, rightMinAlt, leftJointLimit, rightJointLimit, ...
    leftManipulabilityTask, rightManipulabilityTask, leftToolTask, rightToolTask};

moveTheObjectTasks = {rigidGraspTask, leftMinAlt, rightMinAlt, leftJointLimit, rightJointLimit, ...
    cooperativeTask};

stopTheMotionTasks = {leftMinAlt, rightMinAlt, leftJointLimit, rightJointLimit, ...
    leftSetZero, rightSetZero};

unified_list = {rigidGraspTask, leftMinAlt, rightMinAlt, leftJointLimit, rightJointLimit, ...
    leftManipulabilityTask, rightManipulabilityTask,leftToolTask, rightToolTask, ...
    cooperativeTask, leftSetZero, rightSetZero };

actionManager = ActionManager(bimanualSystem);

actionManager.addAction("go to object", goToObjectTasks);
actionManager.addAction("move the object", moveTheObjectTasks);
actionManager.addAction("stop the motion", stopTheMotionTasks);

actionManager.setCurrentAction("go to object");


%% Initialize communication and logging
robotUDP = UDPInterface(realRobot);
logger = SimulationLogger(bimanualSystem, unified_list);

%% Run the closed-loop kinematic simulation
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
    q_dot = actionManager.computeICAT();

    % Integrate both arms and refresh their transforms and Jacobians.
    bimanualSystem.step(q_dot);

    % Send either velocity commands to the physical robots or joint positions to PyBullet, then store the completed sample.
    robotUDP.send(bimanualSystem.time, bimanualSystem);
    logger.update(bimanualSystem.time, bimanualSystem.loopCounter);


    % the switching of the actions
    if action_switch_flag == 0 && ...
        norm(rightArm.orientationError) <= deg2rad(2) && ...
        norm(rightArm.positionError) <= 0.01 && ...
        norm(leftArm.positionError) <= 0.01 && ...
        norm(leftArm.orientationError) <= deg2rad(2)
        % we switch if the error is very small 

        leftArm.connectObject(wTo_initial);
        rightArm.connectObject(wTo_initial);

        action_switch_flag = 1;
        fprintf("Now we move the object\n")


        actionManager.setCurrentAction("move the object");
    end

    
    if action_switch_flag == 1 && ...
        norm(leftArm.positionError_g) <= 0.01 && ...
        norm(leftArm.orientationError_g) <= deg2rad(2)  

        fprintf("Shutting down...\n")
        action_switch_flag = 2;

        actionManager.setCurrentAction("stop the motion");
    end


    if mod(step, round(1/dt)) == 0
        fprintf('t = %.2f s\n', bimanualSystem.time);
    end
    SlowdownToRealtime(dt);
end

%% Review results and release communication resources
logger.plotAll();
delete(robotUDP);
end
