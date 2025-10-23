%% Inverse Kinematics using fsolve for a User-Specified End-Effector Position
clc; clear; close all;

%% User-specified Desired End-Effector Position
px_des = -150;   % desired x-position
py_des = -550;   % desired y-position
pz_des = 70;     % desired z-position
pos_desired = [px_des; py_des; pz_des];

%% Main Script: Solve using fsolve
% Provide an initial guess for the joint angles (in degrees)
initial_guess = [0, -90, 0, -90, 0, 0];

% Set fsolve options to display iterations
options = optimoptions('fsolve', 'Display', 'iter');

% Call fsolve with an anonymous function that passes the desired position
[sol, fval, exitflag, output] = fsolve(@(theta) ik_error_position(theta, pos_desired), initial_guess, options);

disp('Solution found by fsolve:');
disp(sol);
disp('Final error vector:');
disp(fval);

%% ------------------- Local Functions -------------------

% DH Transformation Function
function T = dh_transform(theta, d, a, alpha)
    % Convert angles from degrees to radians
    theta_rad = deg2rad(theta);
    alpha_rad = deg2rad(alpha);
    
    T = [cos(theta_rad), -sin(theta_rad)*cos(alpha_rad), sin(theta_rad)*sin(alpha_rad), a*cos(theta_rad);
         sin(theta_rad),  cos(theta_rad)*cos(alpha_rad), -cos(theta_rad)*sin(alpha_rad), a*sin(theta_rad);
         0,               sin(alpha_rad),                cos(alpha_rad),                d;
         0,               0,                             0,                             1];
end

% Forward Kinematics Function using DH Parameters
function T_final = forwardKinematics(theta)
    % DH parameters for each link: [theta, d, a, alpha]
    % Note: For link 4, we use (theta4 + 90)
    d = [219.34, 0, 0, 0, 109.10, 75.86];
    a = [0, 0, 250, 250, 0, 0];
    alpha = [0, -90, 0, 0, -90, 90];
    
    T_final = eye(4);
    T_final = T_final * dh_transform(theta(1), d(1), a(1), alpha(1));
    T_final = T_final * dh_transform(theta(2), d(2), a(2), alpha(2));
    T_final = T_final * dh_transform(theta(3), d(3), a(3), alpha(3));
    T_final = T_final * dh_transform(theta(4), d(4), a(4), alpha(4));
    T_final = T_final * dh_transform(theta(5), d(5), a(5), alpha(5));
    T_final = T_final * dh_transform(theta(6), d(6), a(6), alpha(6));
end

% Inverse Kinematics Error Function for Position-Only
function f = ik_error_position(theta, pos_desired)
    % Compute current end-effector pose using forward kinematics
    T_current = forwardKinematics(theta);
    pos_current = T_current(1:3,4);
    
    % Position error (3 equations)
    error_pos = pos_current - pos_desired;
    
    % Regularization term: bias toward a preferred configuration
    % (This adds extra equations to uniquely determine a solution.)
    theta_preferred = [30, 45, 60, -30, 15, -45];  % known or preferred configuration
    lambda = 0.01;  % tuning parameter (adjust as necessary)
    error_reg = lambda * (theta(:) - theta_preferred(:));
    
    % Combined error vector: 3 (position) + 6 (regularization) = 9 equations
    f = [error_pos; error_reg];
end