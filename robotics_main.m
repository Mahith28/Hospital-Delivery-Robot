%% hospitalNavigator_dynamic_fast.m - OPTIMIZED VERSION WITH WALL AVOIDANCE
% 1. Map 1 – clean rooms + numbers + names
% 2. Get call (keyboard or QR)
% 3. Map 2 – live navigation with enhanced obstacle avoidance
% 4. Map 3 – final path + stats
% 5. Map 4 – motion analysis with velocity profiles
% --------------------------------------------------------------
close all; clear; clc;

%% ------------------- 1. MAP & ROOMS -------------------
mapResolution = 1; mapHeight = 150; mapWidth = 150;
occMatrix = zeros(mapHeight,mapWidth);

% outer walls
occMatrix(1,:) = 1; occMatrix(end,:) = 1;
occMatrix(:,1) = 1; occMatrix(:,end) = 1;

worldYToRow = @(y) max(1,min(mapHeight,round(mapHeight+1-y)));

% ---- ALL ROOM WALLS ----
% Entrance
occMatrix(worldYToRow(50):worldYToRow(1),1) = 1;
occMatrix(worldYToRow(25):worldYToRow(17),1) = 0;
occMatrix(worldYToRow(50):worldYToRow(1),25) = 1;
occMatrix(worldYToRow(50),2:24) = 1;
occMatrix(worldYToRow(1),2:24) = 1;

% Waiting room
occMatrix(worldYToRow(40):worldYToRow(1),25) = 1;
occMatrix(worldYToRow(20):worldYToRow(17),25) = 0;
occMatrix(worldYToRow(40):worldYToRow(1),75) = 1;
occMatrix(worldYToRow(40),26:74) = 1;
occMatrix(worldYToRow(40),40:43) = 0;
occMatrix(worldYToRow(1),26:74) = 1;

% Reception
occMatrix(worldYToRow(40):worldYToRow(20),75) = 1;
occMatrix(worldYToRow(40):worldYToRow(20),105) = 1;
occMatrix(worldYToRow(30):worldYToRow(27),105) = 0;
occMatrix(worldYToRow(40),76:104) = 1;
occMatrix(worldYToRow(20),76:104) = 1;

% Pharmacy
occMatrix(worldYToRow(20):worldYToRow(1),75) = 1;
occMatrix(worldYToRow(20):worldYToRow(1),105) = 1;
occMatrix(worldYToRow(10):worldYToRow(7),105) = 0;
occMatrix(worldYToRow(20),76:104) = 1;
occMatrix(worldYToRow(1),76:104) = 1;

% Cafeteria
occMatrix(worldYToRow(40):worldYToRow(1),115) = 1;
occMatrix(worldYToRow(20):worldYToRow(17),115) = 0;
occMatrix(worldYToRow(40):worldYToRow(1),150) = 1;
occMatrix(worldYToRow(40),116:149) = 1;
occMatrix(worldYToRow(1),116:149) = 1;

% General Ward
occMatrix(worldYToRow(80):worldYToRow(50),1) = 1;
occMatrix(worldYToRow(80):worldYToRow(50),80) = 1;
occMatrix(worldYToRow(80),2:79) = 1;
occMatrix(worldYToRow(50),2:79) = 1;
occMatrix(worldYToRow(50),40:43) = 0;

% Ward washroom
occMatrix(worldYToRow(90):worldYToRow(80),1) = 1;
occMatrix(worldYToRow(90):worldYToRow(80),80) = 1;
occMatrix(worldYToRow(90),2:79) = 1;
occMatrix(worldYToRow(80),2:79) = 1;
occMatrix(worldYToRow(80),40:43) = 0;

% Staff rest
occMatrix(worldYToRow(140):worldYToRow(100),1) = 1;
occMatrix(worldYToRow(140):worldYToRow(100),10) = 1;
occMatrix(worldYToRow(140),2:9) = 1;
occMatrix(worldYToRow(100),2:9) = 1;
occMatrix(worldYToRow(100),3:6) = 0;

% Staff washroom
occMatrix(worldYToRow(150):worldYToRow(140),1) = 1;
occMatrix(worldYToRow(150):worldYToRow(140),10) = 1;
occMatrix(worldYToRow(150),2:9) = 1;
occMatrix(worldYToRow(140),2:9) = 1;
occMatrix(worldYToRow(140),5:8) = 0;

% Doctor consultation
occMatrix(worldYToRow(150):worldYToRow(100),20) = 1;
occMatrix(worldYToRow(150):worldYToRow(100),80) = 1;
occMatrix(worldYToRow(150),21:79) = 1;
occMatrix(worldYToRow(100),21:75) = 1;
occMatrix(worldYToRow(100),76:80) = 0;

% Lab
occMatrix(worldYToRow(150):worldYToRow(90),90) = 1;
occMatrix(worldYToRow(123):worldYToRow(120),90) = 0;
occMatrix(worldYToRow(150):worldYToRow(90),150) = 1;
occMatrix(worldYToRow(150),91:149) = 1;
occMatrix(worldYToRow(90),91:149) = 1;

% Doctors Rest Room
occMatrix(worldYToRow(80):worldYToRow(50),90) = 1;
occMatrix(worldYToRow(68):worldYToRow(65),90) = 0;
occMatrix(worldYToRow(80):worldYToRow(50),150) = 1;
occMatrix(worldYToRow(80),91:149) = 1;
occMatrix(worldYToRow(50),91:149) = 1;

map = binaryOccupancyMap(occMatrix,mapResolution);

% Create inflated map for collision checking
robotRadius = 0.5; 
Rcells = ceil(robotRadius);
kernel = ones(2*Rcells+1); 
inflated = conv2(occMatrix,kernel,'same')>0;

% ---- waypoints & QR-ready roomMap ----
waypoints = [12.5,5; 41.5,40; 105,28.5; 105,8.5; 115,18.5; ...
             41.5,50; 4.5,100; 75,110; 90,121.5; 90,66.5];

roomMap = containers.Map({...
    'location:Entrance,x:12.5,y:5,z:0',...
    'location:Waiting Room,x:41.5,y:40,z:0',...
    'location:Reception,x:105,y:28.5,z:0',...
    'location:Pharmacy,x:105,y:8.5,z:0',...
    'location:Cafeteria,x:115,y:18.5,z:0',...
    'location:General Ward,x:41.5,y:50,z:0',...
    'location:Staff Resting,x:4.5,y:100,z:0',...
    'location:Doctor Consultation,x:75,y:110,z:0',...
    'location:Lab,x:90,y:121.5,z:0',...
    'location:Doctors Rest Room,x:90,y:66.5,z:0'},...
    num2cell(waypoints,2));

roomNames = keys(roomMap);
roomShort = cellfun(@(s) extractAfter(s,'location:'),roomNames,'UniformOutput',false);

%% ------------------- 2. MAP 1 – CLEAN ROOMS + NUMBERS + NAMES -------------------
fig1 = figure('Position', [100, 100, 800, 600], 'Name','Map 1: Initial Hospital Layout','NumberTitle','off');
show(map); hold on;

% start marker
plot(waypoints(1,1),waypoints(1,2),'gp','MarkerFaceColor','g','MarkerSize',15);

% ---- room numbers ----
for i = 1:numel(roomNames)
    p = roomMap(roomNames{i});
    text(p(1),p(2),sprintf('%d',i),...
        'Color','b','FontWeight','bold','HorizontalAlignment','center',...
        'FontSize',12,'BackgroundColor','white','Margin',1);
end

xlabel('X (m)'); ylabel('Y (m)');
title('Map 1: Hospital Layout - Choose Destination Room');
axis equal tight;
drawnow;

%% ------------------- 3. GET CALL -------------------
fprintf('\n--- CALL RECEIVED ---\n');
fprintf('Available rooms:\n');
for i = 1:numel(roomNames)
    fprintf(' %2d : %s\n',i,roomShort{i});
end

roomNo = input('Enter room number (1-10): ');
while roomNo<1 || roomNo>numel(roomNames)
    roomNo = input('Invalid! Enter room number (1-10): ');
end
targetXY   = roomMap(roomNames{roomNo});
targetName = roomShort{roomNo};
fprintf('Robot called to *%s* (%.1f, %.1f)\n',targetName,targetXY(1),targetXY(2));

%% ------------------- 4. PATH PLANNING SETUP -------------------
worldToGrid = @(xy) [worldYToRow(xy(2)), round(xy(1))];
grid2world  = @(pg) [pg(:,2), mapHeight+1-pg(:,1)];

startRC = worldToGrid(waypoints(1,:));
goalRC  = worldToGrid(targetXY);
pathGrid = plannerAstar_fast(inflated,startRC,goalRC);
if isempty(pathGrid), error('No initial path found!'); end
pathWorld = grid2world(pathGrid);

fprintf('Global path planned with %d waypoints\n', size(pathWorld,1));

%% ------------------- 5. DYNAMIC OBSTACLES -------------------
% Place obstacles strategically along the path
dynPos = zeros(2,2);
dynActive = [true, true];
dynType = {'temporary', 'permanent'};
obstacle_avoided = [false, false];

% Find good positions for obstacles along the path
pathLength = size(pathWorld,1);
obs1_idx = max(2, min(round(pathLength*0.3), pathLength-1));
obs2_idx = max(5, min(round(pathLength*0.6), pathLength-1));

dynPos(1,:) = pathWorld(obs1_idx,:) + [1, -0.5];  % Temporary obstacle
dynPos(2,:) = pathWorld(obs2_idx,:) + [-1, 0.5];  % Permanent obstacle

checkDist = 3.0;
waitTime = 5.0;

%% ------------------- 6. MAP 2 – LIVE NAVIGATION -------------------
fig2 = figure('Position', [150, 150, 800, 600], 'Name','Map 2: Live Navigation','NumberTitle','off');
show(map); hold on;

% Plot initial global path
plot(pathWorld(:,1), pathWorld(:,2), 'r--', 'LineWidth', 1.5, 'DisplayName', 'Planned Path');
plot(waypoints(1,1), waypoints(1,2), 'gp', 'MarkerFaceColor', 'g', 'MarkerSize', 12, 'DisplayName', 'Start');
plot(targetXY(1), targetXY(2), 'mo', 'MarkerFaceColor', 'm', 'MarkerSize', 12, 'DisplayName', 'Target');

% Plot obstacles
plot(dynPos(1,1), dynPos(1,2), 's', 'MarkerFaceColor', 'yellow', 'MarkerEdgeColor', 'black', ...
    'MarkerSize', 15, 'DisplayName', 'Temp Obstacle');
text(dynPos(1,1), dynPos(1,2), 'TEMP', 'HorizontalAlignment', 'center', 'FontWeight', 'bold');

plot(dynPos(2,1), dynPos(2,2), 's', 'MarkerFaceColor', 'red', 'MarkerEdgeColor', 'black', ...
    'MarkerSize', 15, 'DisplayName', 'Perm Obstacle');
text(dynPos(2,1), dynPos(2,2), 'PERM', 'HorizontalAlignment', 'center', 'FontWeight', 'bold');

xlabel('X (m)'); ylabel('Y (m)'); 
title(sprintf('Map 2: Live Navigation to %s', targetName));
legend('Location', 'best');
axis equal tight;

% Initialize robot
pose = [waypoints(1,1), waypoints(1,2), 0]; % [x, y, theta]
hRobot = plotRobot(pose(1), pose(2), pose(3), robotRadius);
hActualPath = plot(pose(1), pose(2), 'b-', 'LineWidth', 2, 'DisplayName', 'Actual Path');

drawnow;

%% ------------------- 7. MAP 4 – MOTION ANALYSIS -------------------
fig4 = figure('Position', [200, 200, 1000, 600], 'Name','Map 4: Motion Analysis','NumberTitle','off');

% Create subplots for different metrics
subplot(2,2,1);
h_velocity = plot(0, 0, 'b-', 'LineWidth', 2);
title('Total Velocity');
xlabel('Time (s)'); ylabel('Velocity (m/s)');
grid on;

subplot(2,2,2);
h_left = plot(0, 0, 'r-', 'LineWidth', 1.5);
hold on;
h_right = plot(0, 0, 'g-', 'LineWidth', 1.5);
title('Wheel Velocities');
xlabel('Time (s)'); ylabel('Velocity (m/s)');
legend('Left Wheel', 'Right Wheel', 'Location', 'best');
grid on;

subplot(2,2,3);
h_distance = plot(0, 0, 'k-', 'LineWidth', 2);
title('Cumulative Distance');
xlabel('Time (s)'); ylabel('Distance (m)');
grid on;

subplot(2,2,4);
h_orientation = plot(0, 0, 'm-', 'LineWidth', 1.5);
title('Robot Orientation');
xlabel('Time (s)'); ylabel('Orientation (rad)');
grid on;

% Initialize logging
maxSteps = 20000;
log.t = zeros(1,maxSteps); 
log.x = zeros(1,maxSteps); 
log.y = zeros(1,maxSteps);
log.v = zeros(1,maxSteps); 
log.w = zeros(1,maxSteps);
log.v_left = zeros(1,maxSteps);
log.v_right = zeros(1,maxSteps);
log.distance = zeros(1,maxSteps);
log.orientation = zeros(1,maxSteps);
log.event = repmat({''},1,maxSteps);
log.idx = 1;

% Initial log
log.t(log.idx) = 0; 
log.x(log.idx) = pose(1); 
log.y(log.idx) = pose(2);
log.v(log.idx) = 0; 
log.w(log.idx) = 0;
log.v_left(log.idx) = 0; 
log.v_right(log.idx) = 0;
log.distance(log.idx) = 0;
log.orientation(log.idx) = pose(3);
log.event{log.idx} = 'Start'; 
log.idx = log.idx + 1;

%% ------------------- 8. MAIN NAVIGATION LOOP -------------------
fprintf('Starting navigation...\n');

% NAVIGATION PARAMETERS
dt = 0.1;
vMax = 1.0; wMax = 2.0;  % Conservative speeds for better control
wheel_base = 0.6;
total_distance = 0;
num_stops = 0;
events_log = {};
path_taken = pose(1:2);

timeSim = 0;
currentWaypoint = 2;
goal_reached = false;
waiting_for_obstacle = false;
obstacle_wait_start = 0;
current_obstacle = 0;
local_reroute_active = false;
local_reroute_waypoints = [];
local_current_waypoint = 1;
reroute_complete = false;

% Remove timeout - let it take as long as needed
while ~goal_reached
    timeSim = timeSim + dt;
    
    % Check if goal reached
    if norm(pose(1:2) - targetXY) < 1.0
        goal_reached = true;
        events_log{end+1} = sprintf('Time %.1f: Goal reached!', timeSim);
        fprintf('*** GOAL REACHED in %.1f seconds ***\n', timeSim);
        break;
    end
    
    % Handle local rerouting
    if local_reroute_active && ~reroute_complete
        if local_current_waypoint <= size(local_reroute_waypoints, 1)
            target_point = local_reroute_waypoints(local_current_waypoint, :);
            
            % Calculate control towards reroute waypoint
            dx = target_point(1) - pose(1);
            dy = target_point(2) - pose(2);
            target_dist = norm([dx, dy]);
            target_angle = atan2(dy, dx);
            
            angle_error = wrapToPi(target_angle - pose(3));
            
            v = min(vMax * 0.7, target_dist * 0.6);  % Slower during rerouting
            w = 1.5 * angle_error;
            
            % Update pose
            pose(1:2) = pose(1:2) + v * dt * [cos(pose(3)), sin(pose(3))];
            pose(3) = wrapToPi(pose(3) + w * dt);
            
            % Check if waypoint reached
            if target_dist < 1.0
                local_current_waypoint = local_current_waypoint + 1;
                fprintf('Reached local reroute waypoint %d/%d\n', ...
                    local_current_waypoint-1, size(local_reroute_waypoints, 1));
            end
            
            % Check if reroute complete (back on global path)
            if local_current_waypoint > size(local_reroute_waypoints, 1)
                reroute_complete = true;
                local_reroute_active = false;
                events_log{end+1} = sprintf('Time %.1f: Local reroute complete, back on global path', timeSim);
                fprintf('Local reroute complete, returning to global path.\n');
                
                % Find closest waypoint on global path
                distances = vecnorm(pathWorld - pose(1:2), 2, 2);
                [~, currentWaypoint] = min(distances);
                currentWaypoint = min(currentWaypoint + 1, size(pathWorld, 1));
            end
        end
        
        % Log data during rerouting
        [v_left, v_right] = calculateWheelVelocities(v, w, wheel_base);
        if log.idx > 1
            step_dist = norm(pose(1:2) - [log.x(log.idx-1), log.y(log.idx-1)]);
            total_distance = total_distance + step_dist;
        end
        
        log.t(log.idx) = timeSim;
        log.x(log.idx) = pose(1);
        log.y(log.idx) = pose(2);
        log.v(log.idx) = v;
        log.w(log.idx) = w;
        log.v_left(log.idx) = v_left;
        log.v_right(log.idx) = v_right;
        log.distance(log.idx) = total_distance;
        log.orientation(log.idx) = pose(3);
        log.event{log.idx} = 'Rerouting';
        log.idx = log.idx + 1;
        
        path_taken = [path_taken; pose(1:2)];
        
        % Update visualization
        if mod(round(timeSim/dt), 3) == 0
            updateVisualization();
        end
        continue;
    end
    
    % Handle obstacle waiting
    if waiting_for_obstacle
        if (timeSim - obstacle_wait_start) >= waitTime
            waiting_for_obstacle = false;
            
            if current_obstacle == 1 % Temporary obstacle
                dynActive(1) = false;
                obstacle_avoided(1) = true;
                events_log{end+1} = sprintf('Time %.1f: Temporary obstacle cleared', timeSim);
                fprintf('Temporary obstacle cleared.\n');
                set(0, 'CurrentFigure', fig2);
                plot(dynPos(1,1), dynPos(1,2), 's', 'MarkerFaceColor', 'white', 'MarkerEdgeColor', 'black', 'MarkerSize', 15);
            else % Permanent obstacle
                % Plan local reroute around permanent obstacle
                local_reroute_active = true;
                reroute_complete = false;
                local_reroute_waypoints = planLocalReroute(pose, dynPos(2,:), targetXY, inflated, mapHeight);
                local_current_waypoint = 1;
                
                events_log{end+1} = sprintf('Time %.1f: Starting local reroute around permanent obstacle', timeSim);
                fprintf('Starting local reroute with %d waypoints.\n', size(local_reroute_waypoints, 1));
                
                % Plot local reroute path
                set(0, 'CurrentFigure', fig2);
                plot(local_reroute_waypoints(:,1), local_reroute_waypoints(:,2), 'c:', 'LineWidth', 1.5, 'DisplayName', 'Local Reroute');
            end
        else
            % Continue waiting
            pause(0.05);
            continue;
        end
    end
    
    % Check for obstacles (only if not already avoided and not rerouting)
    if ~waiting_for_obstacle && ~local_reroute_active
        [obstacle_detected, obs_idx] = checkObstacles(pose, dynPos, dynActive, checkDist);
        
        if obstacle_detected && ~obstacle_avoided(obs_idx)
            waiting_for_obstacle = true;
            current_obstacle = obs_idx;
            obstacle_wait_start = timeSim;
            num_stops = num_stops + 1;
            
            if obs_idx == 1
                event_msg = sprintf('Time %.1f: Temporary obstacle detected - waiting 5s', timeSim);
            else
                event_msg = sprintf('Time %.1f: Permanent obstacle detected - waiting 5s', timeSim);
            end
            
            events_log{end+1} = event_msg;
            fprintf('%s\n', event_msg);
            
            % Log the stop
            log.t(log.idx) = timeSim; 
            log.x(log.idx) = pose(1); 
            log.y(log.idx) = pose(2);
            log.v(log.idx) = 0; 
            log.w(log.idx) = 0;
            log.v_left(log.idx) = 0; 
            log.v_right(log.idx) = 0;
            log.distance(log.idx) = total_distance;
            log.orientation(log.idx) = pose(3);
            log.event{log.idx} = sprintf('Wait: %s obstacle', dynType{obs_idx}); 
            log.idx = log.idx + 1;
            
            continue;
        end
    end
    
    % Normal navigation - follow the path with enhanced wall avoidance
    if ~waiting_for_obstacle && ~local_reroute_active
        if currentWaypoint <= size(pathWorld, 1)
            target_point = pathWorld(currentWaypoint, :);
        else
            target_point = targetXY;
        end
        
        % Calculate distance to target for progress monitoring
        dist_to_target = norm(pose(1:2) - targetXY);
        
        % Enhanced pursuit controller with wall avoidance
        dx = target_point(1) - pose(1);
        dy = target_point(2) - pose(2);
        target_dist = norm([dx, dy]);
        target_angle = atan2(dy, dx);
        
        angle_error = wrapToPi(target_angle - pose(3));
        
        % Base control
        base_v = min(vMax, target_dist * 0.6);
        base_w = 1.8 * angle_error;
        
        % Enhanced obstacle and wall avoidance
        [v, w] = enhancedObstacleAvoidance(pose, base_v, base_w, dynPos, dynActive, checkDist, inflated, mapHeight);
        
        % Apply wall proximity check and adjust if too close to walls
        [v, w] = wallProximityCheck(pose, v, w, inflated, mapHeight, 2.0);
        
        % Update pose
        pose(1:2) = pose(1:2) + v * dt * [cos(pose(3)), sin(pose(3))];
        pose(3) = wrapToPi(pose(3) + w * dt);
        
        % Calculate wheel velocities
        [v_left, v_right] = calculateWheelVelocities(v, w, wheel_base);
        
        % Update distance
        if log.idx > 1
            step_dist = norm(pose(1:2) - [log.x(log.idx-1), log.y(log.idx-1)]);
            total_distance = total_distance + step_dist;
        end
        
        % Log data
        log.t(log.idx) = timeSim;
        log.x(log.idx) = pose(1);
        log.y(log.idx) = pose(2);
        log.v(log.idx) = v;
        log.w(log.idx) = w;
        log.v_left(log.idx) = v_left;
        log.v_right(log.idx) = v_right;
        log.distance(log.idx) = total_distance;
        log.orientation(log.idx) = pose(3);
        log.event{log.idx} = 'Moving';
        log.idx = log.idx + 1;
        
        path_taken = [path_taken; pose(1:2)];
        
        % Update waypoint
        if currentWaypoint <= size(pathWorld, 1) && target_dist < 1.5
            currentWaypoint = currentWaypoint + 1;
            fprintf('Reached waypoint %d/%d, distance to target: %.1f m\n', ...
                currentWaypoint-1, size(pathWorld,1), dist_to_target);
        end
        
        % Update visualization every few steps
        if mod(round(timeSim/dt), 3) == 0
            updateVisualization();
        end
    end
end

% Final log entry
log.t(log.idx) = timeSim; 
log.x(log.idx) = pose(1); 
log.y(log.idx) = pose(2);
log.v(log.idx) = 0; 
log.w(log.idx) = 0;
log.v_left(log.idx) = 0; 
log.v_right(log.idx) = 0;
log.distance(log.idx) = total_distance;
log.orientation(log.idx) = pose(3);
log.event{log.idx} = 'Final Position'; 
log.idx = log.idx + 1;

% Trim logs
final_idx = log.idx - 1;
log.t = log.t(1:final_idx); 
log.x = log.x(1:final_idx); 
log.y = log.y(1:final_idx);
log.v = log.v(1:final_idx); 
log.w = log.w(1:final_idx);
log.v_left = log.v_left(1:final_idx); 
log.v_right = log.v_right(1:final_idx);
log.distance = log.distance(1:final_idx);
log.orientation = log.orientation(1:final_idx);
log.event = log.event(1:final_idx);

%% ------------------- 9. UPDATE MAP 4 WITH FINAL DATA -------------------
if ishandle(fig4)
    set(0, 'CurrentFigure', fig4);
    current_idx = 1:final_idx;
    
    % Update total velocity
    subplot(2,2,1);
    plot(log.t(current_idx), log.v(current_idx), 'b-', 'LineWidth', 2);
    title(sprintf('Total Velocity (Final: %.2f m/s)', log.v(final_idx)));
    xlabel('Time (s)'); ylabel('Velocity (m/s)');
    grid on;
    
    % Update wheel velocities
    subplot(2,2,2);
    plot(log.t(current_idx), log.v_left(current_idx), 'r-', 'LineWidth', 1.5);
    hold on;
    plot(log.t(current_idx), log.v_right(current_idx), 'g-', 'LineWidth', 1.5);
    title('Wheel Velocities');
    xlabel('Time (s)'); ylabel('Velocity (m/s)');
    legend('Left Wheel', 'Right Wheel', 'Location', 'best');
    grid on;
    hold off;
    
    % Update distance
    subplot(2,2,3);
    plot(log.t(current_idx), log.distance(current_idx), 'k-', 'LineWidth', 2);
    title(sprintf('Cumulative Distance (Total: %.1f m)', log.distance(final_idx)));
    xlabel('Time (s)'); ylabel('Distance (m)');
    grid on;
    
    % Update orientation
    subplot(2,2,4);
    plot(log.t(current_idx), log.orientation(current_idx), 'm-', 'LineWidth', 1.5);
    title(sprintf('Robot Orientation (Final: %.2f rad)', log.orientation(final_idx)));
    xlabel('Time (s)'); ylabel('Orientation (rad)');
    grid on;
    
    sgtitle('Map 4: Final Motion Analysis');
end

%% ------------------- 10. MAP 3 – FINAL PATH + STATS -------------------
fig3 = figure('Position', [250, 250, 1200, 600], 'Name','Map 3: Final Path & Statistics','NumberTitle','off');

% Calculate statistics first
total_time = timeSim;
stops = num_stops;
avg_speed = total_distance / total_time;
path_efficiency = total_distance / norm(waypoints(1,:)-targetXY);
obstacles_avoided = sum(obstacle_avoided);
navigation_score = max(0, 10 - (total_time/100) - stops*0.5);

% Create subplot for map and statistics
subplot(1,2,1);
show(map); hold on;

% Plot paths
plot(pathWorld(:,1), pathWorld(:,2), 'r--', 'LineWidth', 1.5, 'DisplayName', 'Planned Path');
plot(path_taken(:,1), path_taken(:,2), 'b-', 'LineWidth', 2, 'DisplayName', 'Actual Path');

% Mark key points
plot(waypoints(1,1), waypoints(1,2), 'gp', 'MarkerFaceColor', 'g', 'MarkerSize', 15, 'DisplayName', 'Start');
plot(targetXY(1), targetXY(2), 'mo', 'MarkerFaceColor', 'm', 'MarkerSize', 15, 'DisplayName', 'Target');

% Mark obstacle locations
if dynActive(1)
    plot(dynPos(1,1), dynPos(1,2), 's', 'MarkerFaceColor', 'yellow', 'MarkerEdgeColor', 'black', 'MarkerSize', 12, 'DisplayName', 'Temp Obstacle');
end
plot(dynPos(2,1), dynPos(2,2), 's', 'MarkerFaceColor', 'red', 'MarkerEdgeColor', 'black', 'MarkerSize', 12, 'DisplayName', 'Perm Obstacle');

xlabel('X (m)'); ylabel('Y (m)');
title('Map 3: Final Path');
legend('Location', 'best');
axis equal tight;

% Statistics panel
subplot(1,2,2);
axis off; % Turn off axes for text display

% Create detailed summary
summary_text = {...
    'NAVIGATION SUMMARY', ...
    '', ...
    sprintf('Destination: %s', targetName), ...
    sprintf('Total Time: %.1f s', total_time), ...
    sprintf('Total Distance: %.1f m', total_distance), ...
    sprintf('Average Speed: %.2f m/s', avg_speed), ...
    sprintf('Number of Stops: %d', stops), ...
    sprintf('Path Efficiency: %.2f', path_efficiency), ...
    '', ...
    'OBSTACLE EVENTS:', ...
    ''};

% Add obstacle events to summary
event_count = 0;
for i = 1:length(events_log)
    if event_count < 8 % Limit to 8 events to prevent overflow
        summary_text{end+1} = events_log{i};
        event_count = event_count + 1;
    end
end

% Add "more events" indicator if there are too many
if length(events_log) > 8
    summary_text{end+1} = sprintf('... and %d more events', length(events_log) - 8);
end

% Display summary as text
text(0.05, 0.95, summary_text, 'Units', 'normalized', ...
     'VerticalAlignment', 'top', 'FontSize', 10, 'FontWeight', 'bold', ...
     'FontName', 'Courier New', 'BackgroundColor', [0.95 0.95 0.95], ...
     'EdgeColor', 'black', 'Margin', 8);


%% ------------------- 11. DISPLAY EVENTS LOG -------------------
fprintf('\n=== EVENTS LOG ===\n');
for i = 1:length(events_log)
    fprintf('%s\n', events_log{i});
end

fprintf('\n=== NAVIGATION COMPLETE ===\n');
fprintf('Total time: %.1f s\n', total_time);
fprintf('Total distance: %.1f m\n', total_distance);
fprintf('Number of stops: %d\n', stops);
fprintf('Average speed: %.2f m/s\n', avg_speed);

%% ------------------- HELPER FUNCTIONS -------------------

function [v, w] = enhancedObstacleAvoidance(pose, v, w, obstacles, obsActive, safe_dist, inflated_map, mapHeight)
    for i = 1:size(obstacles, 1)
        if obsActive(i)
            dist_to_obs = norm(pose(1:2) - obstacles(i, :));
            if dist_to_obs < safe_dist
                % Calculate vector to obstacle
                obs_vec = obstacles(i, :) - pose(1:2);
                obs_angle = atan2(obs_vec(2), obs_vec(1));
                angle_diff = wrapToPi(obs_angle - pose(3));
                
                % Only avoid if obstacle is in front
                if abs(angle_diff) < pi/2
                    % Reduce speed significantly
                    v = v * 0.4;
                    
                    % Determine which side to turn based on wall proximity
                    [left_clear, right_clear] = checkSideClearance(pose, inflated_map, mapHeight, safe_dist);
                    
                    if right_clear && ~left_clear
                        % Turn right (clockwise)
                        w = w - 1.2;
                    elseif left_clear && ~right_clear
                        % Turn left (counter-clockwise)
                        w = w + 1.2;
                    else
                        % Both sides clear, turn away from obstacle
                        w = w + sign(-angle_diff) * 1.0;
                    end
                end
            elseif dist_to_obs < safe_dist * 1.5
                % Moderate speed reduction when approaching obstacles
                v = v * 0.7;
            end
        end
    end
end

function [v, w] = wallProximityCheck(pose, v, w, inflated_map, mapHeight, safe_dist)
    % Check front, left, and right for walls
    front_dist = checkDirection(pose, 0, inflated_map, mapHeight, safe_dist * 2);
    left_dist = checkDirection(pose, pi/2, inflated_map, mapHeight, safe_dist);
    right_dist = checkDirection(pose, -pi/2, inflated_map, mapHeight, safe_dist);
    
    % Adjust behavior based on wall proximity
    if front_dist < safe_dist * 0.8
        % Too close to wall in front, slow down and turn
        v = v * 0.5;
        if left_dist > right_dist
            w = w + 0.8; % Turn left if more space on left
        else
            w = w - 0.8; % Turn right if more space on right
        end
    elseif left_dist < safe_dist * 0.6
        % Too close to wall on left, adjust right
        w = w - 0.4;
        v = v * 0.8;
    elseif right_dist < safe_dist * 0.6
        % Too close to wall on right, adjust left
        w = w + 0.4;
        v = v * 0.8;
    end
end

function dist = checkDirection(pose, angle_offset, inflated_map, mapHeight, max_range)
    % Check distance in a specific direction
    check_angle = pose(3) + angle_offset;
    worldYToRow = @(y) max(1,min(mapHeight,round(mapHeight+1-y)));
    
    for d = 0.5:0.5:max_range
        check_x = pose(1) + d * cos(check_angle);
        check_y = pose(2) + d * sin(check_angle);
        
        grid_x = round(check_x);
        grid_y = worldYToRow(check_y);
        
        if grid_x < 1 || grid_x > size(inflated_map, 2) || ...
           grid_y < 1 || grid_y > size(inflated_map, 1)
            dist = d;
            return;
        end
        
        if inflated_map(grid_y, grid_x)
            dist = d;
            return;
        end
    end
    dist = max_range;
end

function [left_clear, right_clear] = checkSideClearance(pose, inflated_map, mapHeight, safe_dist)
    % Check clearance on left and right sides
    left_dist = checkDirection(pose, pi/2, inflated_map, mapHeight, safe_dist);
    right_dist = checkDirection(pose, -pi/2, inflated_map, mapHeight, safe_dist);
    
    left_clear = left_dist > safe_dist * 0.8;
    right_clear = right_dist > safe_dist * 0.8;
end

function reroute_waypoints = planLocalReroute(pose, obstacle_pos, target, inflated_map, mapHeight)
    % Plan a local reroute around an obstacle
    worldYToRow = @(y) max(1,min(mapHeight,round(mapHeight+1-y)));
    grid2world = @(pg) [pg(:,2), mapHeight+1-pg(:,1)];
    
    % Convert to grid coordinates
    startRC = [worldYToRow(pose(2)), round(pose(1))];
    obstacleRC = [worldYToRow(obstacle_pos(2)), round(obstacle_pos(1))];
    targetRC = [worldYToRow(target(2)), round(target(1))];
    
    % Create temporary inflated map with larger obstacle area
    temp_inflated = inflated_map;
    [X,Y] = meshgrid(...
        max(1,floor(obstacle_pos(1))-3):min(size(inflated_map,2),ceil(obstacle_pos(1))+3),...
        max(1,floor(obstacle_pos(2))-3):min(size(inflated_map,1),ceil(obstacle_pos(2))+3));
    
    % Inflate obstacle area more
    mask = hypot(X-obstacle_pos(1),Y-obstacle_pos(2)) <= 4.0;
    rows = worldYToRow(Y(mask)); cols = X(mask);
    valid = rows>=1 & rows<=size(inflated_map,1) & cols>=1 & cols<=size(inflated_map,2);
    temp_inflated(sub2ind(size(temp_inflated),rows(valid),cols(valid))) = 1;
    
    % Try to find path around obstacle
    reroute_path = plannerAstar_fast(temp_inflated, startRC, targetRC);
    
    if ~isempty(reroute_path)
        reroute_waypoints = grid2world(reroute_path);
        % Simplify the path - take every 3rd point
        if size(reroute_waypoints, 1) > 6
            step = max(1, floor(size(reroute_waypoints, 1) / 6));
            reroute_waypoints = reroute_waypoints(1:step:end, :);
        end
    else
        % Fallback: create a simple arc around the obstacle
        fprintf('Local replanning failed, using fallback arc path.\n');
        obstacle_vec = obstacle_pos - pose(1:2);
        perpendicular = [-obstacle_vec(2), obstacle_vec(1)];
        perpendicular = perpendicular / norm(perpendicular) * 3.0;
        
        arc_point1 = pose(1:2) + perpendicular;
        arc_point2 = obstacle_pos + perpendicular * 1.5;
        
        % Find a point beyond the obstacle towards target
        beyond_obstacle = obstacle_pos + (target - obstacle_pos) * 0.3;
        
        reroute_waypoints = [arc_point1; arc_point2; beyond_obstacle];
    end
end

function [detected, obs_idx] = checkObstacles(pose, obstacles, obsActive, checkDist)
    detected = false;
    obs_idx = 0;
    
    for i = 1:size(obstacles, 1)
        if obsActive(i)
            vec = obstacles(i, :) - pose(1:2);
            dist = norm(vec);
            if dist < checkDist
                ang_obs = atan2(vec(2), vec(1));
                ang_diff = abs(wrapToPi(ang_obs - pose(3)));
                % Check if obstacle is in front of robot
                if ang_diff < pi/2 && dot(vec, [cos(pose(3)), sin(pose(3))]) > 0
                    detected = true;
                    obs_idx = i;
                    return;
                end
            end
        end
    end
end

function clear = isPositionClear(pos, inflated_map, mapHeight)
    % Check if a position is clear of obstacles
    worldYToRow = @(y) max(1,min(mapHeight,round(mapHeight+1-y)));
    grid_pos = [round(pos(1)), worldYToRow(pos(2))];
    if grid_pos(1) >= 1 && grid_pos(1) <= size(inflated_map,2) && ...
       grid_pos(2) >= 1 && grid_pos(2) <= size(inflated_map,1)
        clear = ~inflated_map(grid_pos(2), grid_pos(1));
    else
        clear = false;
    end
end

function [v_left, v_right] = calculateWheelVelocities(v, w, wheel_base)
    v_left = v - w * wheel_base / 2;
    v_right = v + w * wheel_base / 2;
end

function updateVisualization()
    % This function would update the visualization
    % Implementation depends on specific visualization needs
    drawnow limitrate;
end

% Keep your existing A* and helper functions (same as before)
function path = plannerAstar_fast(grid,startRC,goalRC)
    [H,W] = size(grid); N = H*W;
    start = sub2ind([H,W],startRC(1),startRC(2));
    goal  = sub2ind([H,W],goalRC(1),goalRC(2));
    nbrs = [-1 0;1 0;0 -1;0 1;-1 -1;-1 1;1 -1;1 1];
    nbrCost = [1;1;1;1;sqrt(2);sqrt(2);sqrt(2);sqrt(2)];
    g = inf(N,1); f = inf(N,1); parent = zeros(N,1,'int32');
    closed = false(N,1); inOpen = false(N,1);
    g(start) = 0;
    [gr,gc] = ind2sub([H,W],1:N);
    heur = @(i) hypot(gr(i)-goalRC(1),gc(i)-goalRC(2));
    f(start) = heur(start);
    [heap_idx,heap_f,heap_size] = deal(zeros(N,1,'int32'),zeros(N,1),0);
    [heap_idx,heap_f,heap_size] = heapPush(heap_idx,heap_f,heap_size,start,f(start));
    inOpen(start) = true;
    while heap_size>0
        [heap_idx,heap_f,heap_size,cur] = heapPop(heap_idx,heap_f,heap_size);
        inOpen(cur)=false;
        if cur==goal, break; end
        if closed(cur), continue; end
        closed(cur)=true;
        [r,c] = ind2sub([H,W],cur);
        for k=1:8
            nr=r+nbrs(k,1); nc=c+nbrs(k,2);
            if nr<1||nr>H||nc<1||nc>W||grid(nr,nc)||closed(sub2ind([H,W],nr,nc)),continue;end
            nidx = sub2ind([H,W],nr,nc);
            tent = g(cur)+nbrCost(k);
            if tent<g(nidx)
                g(nidx)=tent; f(nidx)=tent+heur(nidx); parent(nidx)=int32(cur);
                if ~inOpen(nidx)
                    [heap_idx,heap_f,heap_size]=heapPush(heap_idx,heap_f,heap_size,nidx,f(nidx));
                    inOpen(nidx)=true;
                end
            end
        end
    end
    if parent(goal)==0, path=[]; return; end
    node=goal; path=[];
    while node~=0
        [r,c]=ind2sub([H,W],node);
        path=[r,c; path];
        node=parent(node);
    end
end

function [hidx,hf,hsize] = heapPush(hidx,hf,hsize,valIdx,valF)
    hsize=hsize+1; hidx(hsize)=valIdx; hf(hsize)=valF;
    ci=hsize;
    while ci>1
        pi=floor(ci/2);
        if hf(pi)<=hf(ci), break; end
        [hf(pi),hf(ci)]=deal(hf(ci),hf(pi));
        [hidx(pi),hidx(ci)]=deal(hidx(ci),hidx(pi));
        ci=pi;
    end
end

function [hidx,hf,hsize,valIdx] = heapPop(hidx,hf,hsize)
    valIdx=hidx(1);
    if hsize==1, hsize=0; return; end
    hidx(1)=hidx(hsize); hf(1)=hf(hsize); hsize=hsize-1;
    i=1;
    while true
        l=i*2; r=i*2+1; smallest=i;
        if l<=hsize && hf(l)<hf(smallest), smallest=l; end
        if r<=hsize && hf(r)<hf(smallest), smallest=r; end
        if smallest==i, break; end
        [hf(i),hf(smallest)]=deal(hf(smallest),hf(i));
        [hidx(i),hidx(smallest)]=deal(hidx(smallest),hidx(i));
        i=smallest;
    end
end

function h = plotRobot(x,y,theta,r)
    L=r*2.5; pts=[L,0; -L/2,L/1.5; -L/2,-L/1.5]';
    Rm=[cos(theta),-sin(theta); sin(theta),cos(theta)];
    P=Rm*pts + [x;y];
    h=fill(P(1,:),P(2,:),'b','FaceAlpha',0.9);
end

function angle = wrapToPi(angle)
    angle = mod(angle + pi, 2*pi) - pi;
end