classdef ActionManager < handle
    %ACTIONMANAGER Store actions and solve the active task-priority stack.
    %
    % An action is represented by a cell array of Task objects. The order in the cell array defines strict priority: element 1 has the highest priority, and each following task uses only the motion left available by the tasks above it.
    %
    % The solver uses the UVMS system velocity convention
    %
    %   ydot = [q_dot; v_nu]
    %
    % where q_dot contains the arm joint velocities and v_nu contains the vehicle velocities expressed in the vehicle frame. Their dimensions are obtained from the robot model when the manager is constructed.

    properties (Access = private)
        actions          % Dictionary: action name -> prioritized task stack.
        currentActionName (1,1) string = "" % Name of the active action.
        dofArm           % Number of manipulator degrees of freedom.
        dofVehicle       % Number of vehicle velocity degrees of freedom.
        dof              % Total dimension of ydot = [q_dot; v_nu].
        satMin           % [dof x 1] original lower system-velocity limits.
        satMax           % [dof x 1] original upper system-velocity limits.
        ActivationTable dictionary = dictionary(string.empty, cell.empty)
        ActivationFunction      % Vector with the transition values
        changingAction = false
        deltaTime = 2    % time to pass from one action to another
    end

    properties (Constant, Access = private)
        % The residual damping objective is generated internally rather than represented by a Task, so its regularization parameters live here.
        residualLambda = 1e-4
        residualThreshold = 0.01
        residualGain = 10
    end

    methods
        function obj = ActionManager(PandaSystem)
            %ACTIONMANAGER Construct an empty action library for a bimanual system.
            %
            % Input:
            %   bimanualSystem - BimanualSim whose two arm dimensions define the control-space size.
            %
            % Output:
            %   obj - Initialized ActionManager with no active action.
            % obj.actions = configureDictionary("string", "cell");
            % obj.dof = numel(bimanualSystem.leftArm.q) + numel(bimanualSystem.rightArm.q);
            % 
            % leftMax = bimanualSystem.leftArm.q_dot_max(:);
            % rightMax = bimanualSystem.rightArm.q_dot_max(:);
            % if numel(leftMax) ~= numel(bimanualSystem.leftArm.q) || numel(rightMax) ~= numel(bimanualSystem.rightArm.q) || any(~isfinite([leftMax; rightMax])) || any([leftMax; rightMax] < 0)
            %     error('ActionManager:InvalidVelocityLimits', 'Each PandaArm must provide one finite, non-negative q_dot_max value for every joint.');
            % end
            % obj.satMax = [leftMax; rightMax];
            % obj.satMin = -obj.satMax;
            obj.actions = configureDictionary("string", "cell");
            obj.dof = numel(PandaSystem.PandaArm.q);

            Max = PandaSystem.PandaArm.q_dot_max(:);
            if numel(Max) ~= numel(PandaSystem.PandaArm.q) || any(~isfinite(Max)) || any(Max < 0)
                error('ActionManager:InvalidVelocityLimits', 'Each PandaArm must provide one finite, non-negative q_dot_max value for every joint.');
            end
            obj.satMax = Max;
            obj.satMin = -obj.satMax;
        end

        function addAction(obj, actionName, taskStack)
            %ADDACTION Register a prioritized task stack under a unique name.
            %
            % Inputs:
            %   actionName - Non-empty string scalar used to identify the action in subsequent calls.
            %   taskStack - 1-by-N cell array of Task objects, ordered from highest to lowest priority.
            %
            % Output:
            %   None. This method updates obj.actions in place.
            actionName = string(actionName);

            if ~isscalar(actionName) || ismissing(actionName) || strlength(strtrim(actionName)) == 0
                error('ActionManager:InvalidActionName', 'Action name must be a non-empty string scalar.');
            end
            actionName = strtrim(actionName);

            if ~iscell(taskStack) || isempty(taskStack) || ~all(cellfun(@(task) isa(task, 'Task'), taskStack))
                error('ActionManager:InvalidTaskStack', 'Task stack must be a non-empty cell array of Task objects.');
            end

            if isKey(obj.actions, actionName)
                error('ActionManager:DuplicateAction', 'An action named "%s" is already registered.', actionName);
            end

            % Dictionary values have cell type; the outer cell stores the complete task stack as the single value associated with the key.
            obj.actions(actionName) = {taskStack};
        end

        function q_dot = computeICAT(obj)
            %COMPUTEICAT Compute arm and vehicle velocity references.
            %
            % Input:
            %   robot - PandaArm containing the current state, transforms, goals and sensor data used by the active tasks.
            %
            % Outputs:
            %   q_dot - [dofArm x 1] manipulator joint velocity [rad/s].
            %
            % Each task first updates its reference rate xdotbar, Jacobian J and activation matrix A. The iCAT recursion then processes the tasks in priority order while preserving higher-priority motion.

            if obj.currentActionName == ""
                error('ActionManager:NoActiveAction', 'Select an action before calling computeICAT.');
            end

            % Select the prioritized list associated with the active action.
            if (obj.changingAction)         % In case the action is changing
                tasks = obj.actions{'unified_list'};
                
                for i = 1:length(tasks)
                    tasks{i}.updateReference();
                    tasks{i}.updateJacobian();
                    tasks{i}.updateActivation();
                    tasks{i}.A = tasks{i}.A * obj.ActivationFunction(i);
                end 
            else
                tasks = obj.actions{obj.currentActionName};

                for i = 1:length(tasks)
                    tasks{i}.updateReference();
                    tasks{i}.updateJacobian();
                    tasks{i}.updateActivation();
                end 
            end

            % Each priority receives only the velocity range left available by the tasks above it. A single scaling factor is applied to every new increment, preserving its direction while enforcing all joint limits.
            q_dot = zeros(obj.dof,1);
            Qp = eye(obj.dof);
            satMinRemaining = obj.satMin;
            satMaxRemaining = obj.satMax;
            K = eye(obj.dof); % Neutral control-space weighting required by the shared saturated iCAT interface.
            for i = 1:length(tasks)
                [Qp, q_dot, ~, ~, ~, satMinRemaining, satMaxRemaining] = iCAT_task(tasks{i}.A, tasks{i}.J, Qp, q_dot, tasks{i}.xdotbar, tasks{i}.lambda, tasks{i}.threshold, tasks{i}.gain, satMinRemaining, satMaxRemaining, obj.satMin, obj.satMax, K);
            end

            % The final residual task minimizes joint velocity only in directions and within velocity bounds left available by the action tasks.
            [~, q_dot] = iCAT_task(eye(obj.dof), eye(obj.dof), Qp, q_dot, zeros(obj.dof,1), obj.residualLambda, obj.residualThreshold, obj.residualGain, satMinRemaining, satMaxRemaining, obj.satMin, obj.satMax, K);
        end

        function setCurrentAction(obj, actionName)
            %SETCURRENTACTION Select an action by name.
            %
            % Input:
            %   actionName - String scalar previously passed to addAction.
            %
            % Output:
            %   None. This method updates obj.currentActionName in place.
            actionName = string(actionName);

            if ~isscalar(actionName) || ismissing(actionName) || strlength(strtrim(actionName)) == 0
                error('ActionManager:InvalidActionName', 'Action name must be a non-empty string scalar.');
            end
            actionName = strtrim(actionName);

            if ~isKey(obj.actions, actionName)
                error('ActionManager:UnknownAction', 'No action named "%s" has been registered.', actionName);
            end

            obj.currentActionName = actionName;
        end


        function compileSmoothChange(obj)
            unified = obj.actions{"unified_list"};
        
            action_keys = obj.actions.keys;
            action_keys = action_keys(action_keys ~= "unified_list");
        
            for i = 1:length(action_keys)
                k = action_keys(i);
                action_list = obj.actions{k};
        
                mask = zeros(size(unified));
                j = 1;
        
                for idx = 1:length(unified)
                    if j <= length(action_list) && unified{idx} == action_list{j}
                        mask(idx) = 1;
                        j = j + 1;
                    end
                end
        
                if j <= length(action_list)
                    error('The action "%s" is not inside the unified list.', k);
                end
        
                obj.ActivationTable{k} = mask;
            end
        
            disp(obj.ActivationTable);
        end


        function [Done] = SmoothActivation(obj, time, previous, new)
            % Create the vector that rapresent the changing from one input to the other
            % Input:
            %     time: time passed
            %     previous: name of the prevoius task
            %     new: name of the new task
            %
            % Output:
            %     Done: boolean value that indicates that the changing phase ended
            %

            if (time >= obj.deltaTime)      % in case the changing phase ended
                obj.setCurrentAction(new);
                obj.changingAction = false;
                Done = true;
                return
            end

            if(obj.changingAction == false)
                obj.changingAction = true;
            end

            unified = obj.actions{"unified_list"};      % Used to understand if some task must change without smoothness

            vec = obj.ActivationTable{previous} - 2 * obj.ActivationTable{new};

            for i = 1:length(vec)   % For each task in the unified list
                if isa(unified{i}, 'ConstrainedVelocityTask')                   % If the task is the rigid constraint
                    obj.ActivationFunction(i) = max(obj.ActivationTable{previous}(i), obj.ActivationTable{new}(i));        % No smooth change
                else
                    switch vec(i)
                        case 0          % 00
                            obj.ActivationFunction(i) = 0;
                        case -2         % 01
                            obj.ActivationFunction(i) = IncreasingBellShapedFunction(0, obj.deltaTime, 0, 1, time);
                        case 1          % 10
                            obj.ActivationFunction(i) = DecreasingBellShapedFunction(0, obj.deltaTime, 0, 1, time);
                        case -1         % 11
                            obj.ActivationFunction(i) = 1;
                    end
                end
            end

            Done = false;

        end
    end
end
