% Time vector
timeVec = (0:49)';

% Assume jointAngles_all is an Nx6 matrix
angle1 = [timeVec, jointAngles_all(:, 1)];
angle2 = [timeVec, jointAngles_all(:, 2)];
angle3 = [timeVec, jointAngles_all(:, 3)];
angle4 = [timeVec, jointAngles_all(:, 4)];
angle5 = [timeVec, jointAngles_all(:, 5)];
angle6 = [timeVec, jointAngles_all(:, 6)];

disp(jointAngles_all(:, 2));
