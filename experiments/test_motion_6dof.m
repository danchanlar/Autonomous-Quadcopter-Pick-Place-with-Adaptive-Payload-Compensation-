
clear;
clc;
close all;

addpath('models');

P = parameters();

% Simulation duration
t = 0:P.dt:5;

% Unloaded drone
[m, J, cog] = payload_model(0, 0, P);

% Initial state
X0 = zeros(12,1);

X0(3) = 2;          % Initial altitude
X0(5) = 10*pi/180;  % Initial pitch

% Thrust compensating for tilt
T = m * P.g / cos(X0(5));

% No applied torques
tau = zeros(3,1);

% No external disturbances
F_ext = zeros(3,1);
tau_ext = zeros(3,1);

% Nonlinear dynamic system
dynamics = @(time, X) quadcopter_dynamics( ...
    X, T, tau, m, J, F_ext, tau_ext, P);

% Numerical integration
[t, X] = ode45(dynamics, t, X0);

% Position
x = X(:,1);
y = X(:,2);
z = X(:,3);

% Linear velocities
vx = X(:,7);
vy = X(:,8);
vz = X(:,9);

% Plot 3D trajectory
figure;

plot3(x, y, z, 'b', 'LineWidth', 2);
hold on;

plot3(x(1), y(1), z(1), ...
      'go', 'MarkerSize', 8, 'LineWidth', 2);

plot3(x(end), y(end), z(end), ...
      'ro', 'MarkerSize', 8, 'LineWidth', 2);

xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');
title('ANKA V3 - Open-Loop 6-DOF Motion');

legend('Trajectory', 'Start', 'End');
grid on;
view(3);

% Plot state evolution
figure;

subplot(3,1,1);
plot(t, x, 'b', ...
     t, y, 'r', ...
     t, z, 'g', 'LineWidth', 1.5);
ylabel('Position (m)');
legend('X', 'Y', 'Z');
grid on;

subplot(3,1,2);
plot(t, vx, 'b', ...
     t, vy, 'r', ...
     t, vz, 'g', 'LineWidth', 1.5);
ylabel('Velocity (m/s)');
legend('Vx', 'Vy', 'Vz');
grid on;

subplot(3,1,3);
plot(t, X(:,4:6)*180/pi, 'LineWidth', 1.5);
ylabel('Angle (deg)');
xlabel('Time (s)');
legend('Roll', 'Pitch', 'Yaw');
grid on;

% Numerical results
fprintf('\n--- EXPERIMENT 4 RESULTS ---\n');
fprintf('Final X position: %.4f m\n', x(end));
fprintf('Final Y position: %.4f m\n', y(end));
fprintf('Final altitude: %.4f m\n', z(end));
fprintf('Final X velocity: %.4f m/s\n', vx(end));
fprintf('Maximum altitude deviation: %.8f m\n', ...
        max(abs(z - X0(3))));

