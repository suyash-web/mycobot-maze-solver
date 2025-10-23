clc; clear; close all;

% -------- STEP 1: Load image --------
filename = 'images/maze7final.jpeg';  % Replace with your image
I = imread(filename);
if size(I,3)==3
    grayI = rgb2gray(I);
else
    grayI = I;
end

% Threshold and cleanup to isolate paper/maze region
level = graythresh(grayI);
BW = imbinarize(grayI, level);
BW = imclose(BW, strel('disk', 5));
BW = imopen(BW, strel('disk', 5));

% Find largest connected region = white maze zone
CC = bwconncomp(BW);
numPixels = cellfun(@numel, CC.PixelIdxList);
[~, idx] = max(numPixels);
BWpaper = false(size(BW));
BWpaper(CC.PixelIdxList{idx}) = true;

% Crop to bounding box of maze
props = regionprops(BWpaper, 'BoundingBox');
bb = round(props.BoundingBox);  % x, y, width, height
I = imcrop(I, bb);  % Replace original I with cropped maze
[h, w, ~] = size(I);  % Update size after crop

% -------- STEP 2: Detect Red and Green Circles --------
hsvImg = rgb2hsv(I);
H = hsvImg(:,:,1); S = hsvImg(:,:,2); V = hsvImg(:,:,3);

maskRed = ((H >= 0.0 & H <= 0.10) | (H >= 0.85 & H <= 1.0)) & (S >= 0.2) & (V >= 0.2);
maskGreen = (H >= 0.15 & H <= 0.5) & (S >= 0.1) & (V >= 0.1);
maskGreen = imopen(maskGreen, strel('disk', 5));

% -------- STEP 3: Binarize Maze While Preserving Wall Thickness --------
grayMaze = rgb2gray(I);
thresholdValue = 200;
BWmaze = grayMaze < thresholdValue;
BWclean = ~BWmaze;
walls = ~BWclean;
walls_dilated = imdilate(walls, strel('disk', 20));
BWclean = ~walls_dilated;
% figure; imshow(BWclean); hold on;
% Get red and green centroids
startStats = regionprops(maskRed, 'Centroid');
endStats = regionprops(maskGreen, 'Centroid');
if isempty(startStats) || isempty(endStats)
    error('Start or End marker not detected!');
end
startPt = round(startStats(1).Centroid);
endPt = round(endStats(1).Centroid);

% Carve walkable regions around start and end
radius = 60;
[X, Y] = meshgrid(-radius:radius, -radius:radius);
circleMask = (X.^2 + Y.^2) <= radius^2;
[hh, ww] = size(BWclean);
for pt = [startPt; endPt]'
    cx = pt(1); cy = pt(2);
    for i = 1:size(circleMask,1)
        for j = 1:size(circleMask,2)
            dx = j - radius - 1; dy = i - radius - 1;
            x = cx + dx; y = cy + dy;
            if x >= 1 && x <= ww && y >= 1 && y <= hh && circleMask(i,j)
                BWclean(y,x) = 1;
            end
        end
    end
end

% -------- BFS Pathfinding --------
[pathFound, pathXY] = bfs_maze(BWclean, startPt, endPt);
if ~pathFound
    error('❌ No path found between red and green.');
end

% -------- Sample 10 Waypoints AFTER BFS --------
numSteps = 50;
dists = [0; cumsum(sqrt(sum(diff(pathXY).^2,2)))];
totalLen = dists(end);
stepSize = totalLen / (numSteps - 1);
samplePoints = zeros(numSteps,2);
samplePoints(1,:) = pathXY(1,:);
for i = 2:numSteps
    currDist = (i-1)*stepSize;
    samplePoints(i,:) = interpolatePathPoint(pathXY, dists, currDist);
end

% -------- Convert to Real-World Coordinates --------
pixelScale = 150 / w; 
realX = (w - samplePoints(:,1)) * pixelScale; 
realY = samplePoints(:,2) * pixelScale;
mappedCoordinates = [realX, realY];
zValue = 150;
Wp = createWp(mappedCoordinates, zValue);
assignin('base', 'Finalvalue', Wp);
disp(Wp);
% -------- Visualization --------
figure; imshow(I); hold on;
plot(samplePoints(:,1), samplePoints(:,2), 'r-', 'LineWidth', 2);
plot(startPt(1), startPt(2), 'go', 'MarkerSize', 10, 'LineWidth', 2);
plot(endPt(1), endPt(2), 'ro', 'MarkerSize', 10, 'LineWidth', 2);
title('✅ Shortest Path with 10 Waypoints');

figure;
scatter(realX, realY, 80, 'filled');
title('World Coordinates (mm)');
xlabel('X (mm)'); ylabel('Y (mm)');
axis equal; grid on; xlim([0 150]); ylim([0 150]);
xticks = get(gca, 'XTick');        % get the original X ticks
yticks = get(gca, 'YTick');        % get the original Y ticks

xlabels = -(xticks + 150);            % map from 0–150 → -150 to 0
ylabels = -(yticks + 400);            % map from 0–150 → -400 to -250

set(gca, 'XTickLabel', xlabels);   % apply new X labels
set(gca, 'YTickLabel', ylabels);  

% -------- Helper Functions --------
function pt = interpolatePathPoint(pathXY, dists, targetDist)
    if targetDist <= 0, pt = pathXY(1,:); return; end
    if targetDist >= dists(end), pt = pathXY(end,:); return; end
    idx = find(dists <= targetDist, 1, 'last');
    x1 = pathXY(idx,1); y1 = pathXY(idx,2);
    x2 = pathXY(idx+1,1); y2 = pathXY(idx+1,2);
    frac = (targetDist - dists(idx)) / (dists(idx+1) - dists(idx));
    pt = [(1-frac)*x1 + frac*x2, (1-frac)*y1 + frac*y2];
end

function Wp = createWp(mappedCoordinates, zValue)
    Wp = [mappedCoordinates(:,1)'; mappedCoordinates(:,2)'; repmat(zValue, 1, size(mappedCoordinates,1))];
    Wp(1,:) = -(Wp(1,:) + 150);
    Wp(2,:) = -(Wp(2,:) + 400);
    jointAngles=inversee(Wp);
end

function [found, pathXY] = bfs_maze(bw, startPt, endPt)
    [h, w] = size(bw);
    visited = false(h, w); parent = zeros(h, w, 2, 'int32');
    queue = startPt([2 1]); visited(queue(1), queue(2)) = true;
    dirs = [-1 0; 1 0; 0 -1; 0 1]; found = false;

    while ~isempty(queue)
        current = queue(1,:); queue(1,:) = [];
        if isequal(current, endPt([2 1])), found = true; break; end
        for i = 1:4
            ny = current(1) + dirs(i,1); nx = current(2) + dirs(i,2);
            if ny >= 1 && ny <= h && nx >= 1 && nx <= w && bw(ny, nx) && ~visited(ny, nx)
                visited(ny, nx) = true;
                parent(ny, nx, :) = current;
                queue(end+1, :) = [ny, nx];
            end
        end
    end

    pathXY = [];
    if ~found, return; end
    curr = endPt([2 1]);
    while ~isequal(curr, startPt([2 1]))
        pathXY = [curr(2), curr(1); pathXY]; %#ok<AGROW>
        pr = parent(curr(1), curr(2), 1); pc = parent(curr(1), curr(2), 2);
        curr = [pr, pc];
    end
    pathXY = [startPt; pathXY];
end

    function jointAngles_all = inversee(Wp)
    % Create the rigidBodyTree with modified DH parameters
    robot = rigidBodyTree('DataFormat', 'row');

    % Define the DH parameters (a, alpha, d, theta_offset)
    dh_params = [
        0       0          210     0;       % Joint 1
        0       -pi/2      0       0;       % Joint 2
        250     0          0       0;       % Joint 3
        250     0          109.5   0;       % Joint 4
        0       -pi/2      107     0;       % Joint 5
        0       pi/2       76.2    0;       % Joint 6
    ];

    % Add bodies and joints
    for i = 1:6
        body = rigidBody(['body', num2str(i)]);
        joint = rigidBodyJoint(['joint', num2str(i)], 'revolute');
        setFixedTransform(joint, dh_params(i,:), 'mdh');
        body.Joint = joint;

        if i == 1
            addBody(robot, body, 'base');
        else
            addBody(robot, body, ['body', num2str(i-1)]);
        end
    end

    % Add end-effector
    ee = rigidBody('ee');
    setFixedTransform(ee.Joint, eye(4));
    addBody(robot, ee, 'body6');

    % Initialize inverse kinematics solver
    ik = inverseKinematics('RigidBodyTree', robot);

    % Define weights for IK solution
    weights = [1 1 1 1 1 1];  % xyz + orientation

    % Initial guess (can be zeros or prior solution)
    initialGuess = [-124 -38 102 -156 -94 27];

    % Preallocate joint angle matrix
    jointAngles_all = zeros(size(Wp,2), 6); % N x 6
    disp(jointAngles_all);
    % Loop through each waypoint
    for i = 1:size(Wp, 2)
        x = Wp(1, i);
        y = Wp(2, i);
        z = Wp(3, i);

        % Create pose with position and fixed orientation
        targetPosition = [x, y, z];
        targetOrientation = eul2quat([0, pi, 0]);  % [ZYX]
        targetPose = trvec2tform(targetPosition) * quat2tform(targetOrientation);

        % Solve inverse kinematics
        [configSol, ~] = ik('ee', targetPose, weights, initialGuess);
        configSol_deg = rad2deg(configSol);

        % Save joint angles
        jointAngles_all(i, :) = configSol_deg;

        % Optional: update guess to improve next solution
        initialGuess = configSol;
        
        % Optional display
        % fprintf('targetPosition = [%.4f, %.4f, %.4f];\n', x, y, z);
        % fprintf('Joint Angles (deg): ');
        % disp(configSol_deg);
        fileName = fullfile('joint_angles.csv');  % 📄 Set file name
    csvwrite(fileName, jointAngles_all);  % Save to CSV
    fprintf('✅ Joint angles saved to %s\n', fileName);
    end
    assignin('base', 'jointAngles_all', jointAngles_all);
    end
