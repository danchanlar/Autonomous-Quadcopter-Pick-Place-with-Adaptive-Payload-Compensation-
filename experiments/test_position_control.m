
clear;
clc;
close all;

addpath('models');
addpath('controllers');
addpath('estimation');

P = parameters();

% Simulation parameters
dt = P.dt;
t = 0:dt:32;
N = length(t);

% Physical properties
[m, J, cog] = payload_model(0, 0, P);

% Known unloaded mass
m_hat = P.mass;

% Estimated inertia
J_hat = inertia_estimator(m_hat, P);

% Initial state
X = zeros(12,N);
X(3,1) = 2;

% Desired velocity and acceleration
vel_ref = zeros(3,1);
acc_ref = zeros(3,1);

% Desired yaw
yaw_ref = 0;

% External disturbances
F_ext = zeros(3,1);
tau_ext = zeros(3,1);

% Data storage
pos_ref_log = zeros(3,N);
eta_ref_log = zeros(3,N);
motor_log = zeros(4,N);
thrust_log = zeros(1,N);
sat_log = zeros(1,N);

for k = 1:N

    % Desired waypoints
    if t(k) < 3

        pos_ref = [0; 0; 2];

    elseif t(k) < 12

        pos_ref = [3; 2; 3];

    elseif t(k) < 22

        pos_ref = [-2; 3; 2.5];

    else

        pos_ref = [0; 0; 2];

    end

    % Outer position control loop
    [T_des, eta_ref] = position_controller( ...
        X(:,k), pos_ref, vel_ref, ...
        acc_ref, yaw_ref, m_hat, P);

    % Inner attitude control loop
    tau_des = attitude_controller( ...
        X(4:6,k), X(10:12,k), ...
        eta_ref, J_hat, P);

    % Motor allocation
    [omega_motors, saturated] = ...
        motor_allocation(T_des, tau_des, P);

    % Achieved control inputs
    [T_actual, tau_actual] = ...
        motor_model(omega_motors, P);

    % Nonlinear quadcopter dynamics
    X_dot = quadcopter_dynamics( ...
        X(:,k), T_actual, tau_actual, ...
        m, J, F_ext, tau_ext, P);

    % Store data
    pos_ref_log(:,k) = pos_ref;
    eta_ref_log(:,k) = eta_ref;
    motor_log(:,k) = omega_motors;
    thrust_log(k) = T_actual;
    sat_log(k) = saturated;

    % Numerical integration
    if k < N

        X(:,k+1) = X(:,k) + dt*X_dot;

    end

end

% Tracking error
pos_error = pos_ref_log - X(1:3,:);

% RMSE for each coordinate
RMSE = sqrt(mean(pos_error.^2,2));

% Final position error
final_error = norm(pos_error(:,end));

% Numerical results
fprintf('\n--- EXPERIMENT 7 RESULTS ---\n');

fprintf('X RMSE: %.6f m\n', RMSE(1));
fprintf('Y RMSE: %.6f m\n', RMSE(2));
fprintf('Z RMSE: %.6f m\n', RMSE(3));

fprintf('Final X: %.6f m\n', X(1,end));
fprintf('Final Y: %.6f m\n', X(2,end));
fprintf('Final Z: %.6f m\n', X(3,end));

fprintf('Final position error: %.6f m\n', ...
        final_error);

fprintf('Final velocity norm: %.6f m/s\n', ...
        norm(X(7:9,end)));

fprintf('Motor saturation samples: %d\n', ...
        sum(sat_log));

% Figure 1: 3D trajectory
figure;

plot3(X(1,:), X(2,:), X(3,:), ...
      'b', 'LineWidth', 2);

hold on;

waypoints = [0, 3, -2, 0;
             0, 2,  3, 0;
             2, 3, 2.5, 2];

plot3(waypoints(1,:), waypoints(2,:), ...
      waypoints(3,:), 'ro', ...
      'MarkerSize', 8, 'LineWidth', 2);

xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');

title('ANKA V3 - Closed-Loop 3D Position Control');

legend('Actual trajectory', 'Waypoints');

grid on;
view(3);

% Figure 2: Position tracking
figure;

names = {'X', 'Y', 'Z'};

for i = 1:3

    subplot(3,1,i);

    plot(t, pos_ref_log(i,:), ...
         'k--', 'LineWidth', 1.5);

    hold on;

    plot(t, X(i,:), ...
         'b', 'LineWidth', 1.5);

    ylabel([names{i}, ' (m)']);

    legend('Desired', 'Actual');

    grid on;

end

xlabel('Time (s)');

% Figure 3: Orientation tracking
figure;

names = {'Roll', 'Pitch', 'Yaw'};

for i = 1:3

    subplot(3,1,i);

    plot(t, eta_ref_log(i,:)*180/pi, ...
         'k--', 'LineWidth', 1.5);

    hold on;

    plot(t, X(i+3,:)*180/pi, ...
         'b', 'LineWidth', 1.5);

    ylabel([names{i}, ' (deg)']);

    legend('Desired', 'Actual');

    grid on;

end

xlabel('Time (s)');

% Figure 4: Control inputs
figure;

subplot(2,1,1);

plot(t, motor_log', 'LineWidth', 1.5);

ylabel('Motor speed (rad/s)');

legend('M1', 'M2', 'M3', 'M4');

grid on;

subplot(2,1,2);

plot(t, thrust_log, 'LineWidth', 1.5);

ylabel('Thrust (N)');
xlabel('Time (s)');

grid on;

