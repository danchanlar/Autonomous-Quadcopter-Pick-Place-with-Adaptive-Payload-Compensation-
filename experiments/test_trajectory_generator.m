
clear;
clc;
close all;

addpath('mission');

P = parameters();

t = 0:P.dt:60;
N = length(t);

% Reference storage
pos_ref_log = zeros(3,N);
vel_ref_log = zeros(3,N);
acc_ref_log = zeros(3,N);

for k = 1:N

    [pos_ref, vel_ref, acc_ref, yaw_ref] = ...
        mission_reference(t(k));

    pos_ref_log(:,k) = pos_ref;
    vel_ref_log(:,k) = vel_ref;
    acc_ref_log(:,k) = acc_ref;

end

% Reference velocity and acceleration magnitudes
speed = sqrt(sum(vel_ref_log.^2,1));
acceleration = sqrt(sum(acc_ref_log.^2,1));

% Endpoint validation
tol = 1e-8;

segments = [
    3, 8;
    16, 21;
    24, 31;
    36, 41;
    48, 56
];

for i = 1:size(segments,1)

    [p0,v0,a0] = mission_reference(segments(i,1));

    [pf,vf,af] = mission_reference(segments(i,2));

    assert(norm(v0) < tol);
    assert(norm(vf) < tol);

    assert(norm(a0) < tol);
    assert(norm(af) < tol);

end

assert(norm(pos_ref_log(:,1)-[0;0;2]) < tol);
assert(norm(pos_ref_log(:,end)-[0;0;2]) < tol);

% Numerical results
fprintf('\n--- EXPERIMENT 9 RESULTS ---\n');

fprintf('Maximum reference velocity: %.6f m/s\n', ...
        max(speed));

fprintf('Maximum reference acceleration: %.6f m/s^2\n', ...
        max(acceleration));

fprintf('Final reference position:\n');
disp(pos_ref_log(:,end));

fprintf('Final reference velocity: %.6f m/s\n', ...
        speed(end));

fprintf('Final reference acceleration: %.6f m/s^2\n', ...
        acceleration(end));

fprintf('Trajectory endpoint tests: PASSED\n');

% Figure 1: Reference trajectory
figure;

plot3(pos_ref_log(1,:), ...
      pos_ref_log(2,:), ...
      pos_ref_log(3,:), ...
      'b', 'LineWidth', 2);

hold on;

waypoints = [0, 2, 2, 5, 5, 0;
             0, 1, 1,-2,-2, 0;
             2, 1, 3, 3, 1, 2];

plot3(waypoints(1,:), ...
      waypoints(2,:), ...
      waypoints(3,:), ...
      'ro', 'MarkerSize', 8, 'LineWidth', 2);

xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');

title('ANKA V3 - Quintic Reference Trajectory');

legend('Reference trajectory', 'Waypoints');

grid on;
view(3);

% Figure 2: Position, velocity and acceleration
figure;

subplot(3,1,1);

plot(t, pos_ref_log', 'LineWidth', 1.5);

ylabel('Position (m)');
legend('X','Y','Z');
grid on;

subplot(3,1,2);

plot(t, vel_ref_log', 'LineWidth', 1.5);

ylabel('Velocity (m/s)');
legend('Vx','Vy','Vz');
grid on;

subplot(3,1,3);

plot(t, acc_ref_log', 'LineWidth', 1.5);

ylabel('Acceleration (m/s^2)');
xlabel('Time (s)');
legend('Ax','Ay','Az');
grid on;

% Figure 3: Velocity and acceleration magnitudes
figure;

subplot(2,1,1);

plot(t, speed, 'b', 'LineWidth', 1.5);

ylabel('Speed (m/s)');
grid on;

subplot(2,1,2);

plot(t, acceleration, 'r', 'LineWidth', 1.5);

ylabel('Acceleration (m/s^2)');
xlabel('Time (s)');
grid on;

