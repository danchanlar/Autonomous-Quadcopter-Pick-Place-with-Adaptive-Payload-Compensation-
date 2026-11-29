
clear;
clc;
close all;

addpath('models');

P = parameters();

dt = P.dt;
t = 0:dt:15;
N = length(t);

% Actual payload mass
payload_true = 0.4;

% Initial gripper state
G.pressure = 0;
G.attached = false;

% Level orientation
eta = zeros(3,1);

% Data storage
pressure_log = zeros(1,N);
force_log = zeros(1,N);
required_log = zeros(1,N);
margin_log = zeros(1,N);

attached_log = zeros(1,N);
command_log = zeros(1,N);
contact_log = zeros(1,N);
supported_log = zeros(1,N);
failure_log = zeros(1,N);

acc_log = zeros(3,N);

for k = 1:N

    tk = t(k);

    % Vacuum activation command
    command = (tk >= 2 && tk < 12);

    % Contact with object on supporting surface
    supported = (tk >= 2 && tk < 4) ...
                || (tk >= 12);

    % Maintain contact while object is attached
    contact = supported || G.attached;

    % Default acceleration
    acceleration = zeros(3,1);

    % Simulated upward acceleration
    if tk >= 4 && tk < 6

        acceleration = [0; 0; 0.5];

    % Simulated horizontal acceleration
    elseif tk >= 6 && tk < 9

        acceleration = [0.5; -0.3; 0];

    % Simulated deceleration
    elseif tk >= 9 && tk < 12

        acceleration = [-0.4; 0.2; -0.3];

    end

    % Update vacuum gripper
    [G, F_vac, F_required, margin, failed] = ...
        vacuum_gripper( ...
            G, command, contact, supported, ...
            payload_true, acceleration, ...
            eta, dt, P);

    % Store results
    pressure_log(k) = G.pressure;

    force_log(k) = F_vac;
    required_log(k) = F_required;
    margin_log(k) = margin;

    attached_log(k) = G.attached;
    command_log(k) = command;
    contact_log(k) = contact;
    supported_log(k) = supported;
    failure_log(k) = failed;

    acc_log(:,k) = acceleration;

end

%% PERFORMANCE EVALUATION

attach_idx = find(diff([0, attached_log]) == 1);

release_idx = find(diff([0, attached_log]) == -1);

flight_idx = (t >= 4) & (t < 12);

fprintf('\n--- EXPERIMENT 10 RESULTS ---\n');

fprintf('Payload mass: %.4f kg\n', payload_true);

fprintf('Maximum vacuum pressure: %.4f kPa\n', ...
        max(pressure_log)/1000);

fprintf('Maximum suction force: %.6f N\n', ...
        max(force_log));

fprintf('Maximum design holding force in flight: %.6f N\n', ...
        max(required_log(flight_idx)));

fprintf('Minimum safety margin in flight: %.6f N\n', ...
        min(margin_log(flight_idx)));

fprintf('Attachment events: %d\n', ...
        length(attach_idx));

fprintf('Release events: %d\n', ...
        length(release_idx));

fprintf('Suction failures: %d\n', ...
        sum(failure_log));

if ~isempty(attach_idx)

    fprintf('Attachment time: %.4f s\n', ...
            t(attach_idx(1)));

    fprintf('Attachment delay: %.4f s\n', ...
            t(attach_idx(1))-2);

end

if ~isempty(release_idx)

    fprintf('Release time: %.4f s\n', ...
            t(release_idx(1)));

end

fprintf('Final vacuum pressure: %.6f kPa\n', ...
        pressure_log(end)/1000);

%% AUTOMATIC VALIDATION

assert(length(attach_idx) == 1);
assert(length(release_idx) == 1);

assert(all(attached_log(flight_idx) == 1));
assert(all(margin_log(flight_idx) >= 0));

assert(sum(failure_log) == 0);
assert(attached_log(end) == 0);

assert(pressure_log(end) < 100);

fprintf('\nALL VACUUM GRIPPER TESTS PASSED.\n');

%% FIGURE 1: PRESSURE AND SUCTION FORCE

figure;

subplot(3,1,1);

plot(t, pressure_log/1000, ...
     'b', 'LineWidth', 1.5);

hold on;

plot(t, P.vacuum_attach_pressure/1000 ...
        * ones(1,N), 'k--');

ylabel('Pressure (kPa)');

legend('Vacuum pressure', ...
       'Attachment threshold');

title('ANKA V3 - Vacuum Gripper Dynamics');

grid on;

subplot(3,1,2);

plot(t, force_log, ...
     'b', 'LineWidth', 1.5);

hold on;

plot(t, required_log, ...
     'r--', 'LineWidth', 1.5);

ylabel('Force (N)');

legend('Available suction', ...
       'Design holding force');

grid on;

subplot(3,1,3);

plot(t, margin_log, ...
     'b', 'LineWidth', 1.5);

hold on;

plot(t, zeros(1,N), 'k--');

ylabel('Margin (N)');
xlabel('Time (s)');

grid on;

%% FIGURE 2: GRIPPER STATES

figure;

subplot(4,1,1);

stairs(t, command_log, ...
       'b', 'LineWidth', 1.5);

ylabel('Pump');
ylim([-0.1,1.1]);
grid on;

subplot(4,1,2);

stairs(t, contact_log, ...
       'b', 'LineWidth', 1.5);

hold on;

stairs(t, supported_log, ...
       'r--', 'LineWidth', 1.5);

ylabel('Contact');

legend('Contact','Supported');

ylim([-0.1,1.1]);
grid on;

subplot(4,1,3);

stairs(t, attached_log, ...
       'g', 'LineWidth', 1.5);

ylabel('Attached');
ylim([-0.1,1.1]);
grid on;

subplot(4,1,4);

stairs(t, failure_log, ...
       'r', 'LineWidth', 1.5);

ylabel('Failure');
xlabel('Time (s)');
ylim([-0.1,1.1]);
grid on;

%% FIGURE 3: PAYLOAD ACCELERATION

figure;

plot(t, acc_log', 'LineWidth', 1.5);

xlabel('Time (s)');
ylabel('Acceleration (m/s^2)');

legend('Ax','Ay','Az');

title('Simulated Payload Acceleration');

grid on;

