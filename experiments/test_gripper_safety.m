
clear;
clc;
close all;

addpath('models');

P = parameters();

dt = P.dt;

eta = zeros(3,1);
acc = zeros(3,1);

payload = 0.4;

fprintf('\n--- EXPERIMENT 10.2 ---\n');
fprintf('VACUUM GRIPPER SAFETY TESTS\n\n');

%% TEST 1: Pump active without contact

G.pressure = 0;
G.attached = false;

for k = 1:300

    [G,F,Fr,M,failed] = vacuum_gripper( ...
        G,true,false,false,payload, ...
        acc,eta,dt,P);

end

assert(~G.attached);
assert(G.pressure < 100);

fprintf('Test 1 - No contact: PASSED\n');

%% TEST 2: Insufficient vacuum pressure

G.pressure = 0;
G.attached = false;

for k = 1:10

    [G,F,Fr,M,failed] = vacuum_gripper( ...
        G,true,true,true,payload, ...
        acc,eta,dt,P);

end

assert(~G.attached);
assert(G.pressure < P.vacuum_attach_pressure);

fprintf('Test 2 - Insufficient vacuum: PASSED\n');

%% TEST 3: Excessive payload mass

G.pressure = 0;
G.attached = false;

heavy_payload = 1.0;

for k = 1:300

    [G,F,Fr,M,failed] = vacuum_gripper( ...
        G,true,true,true,heavy_payload, ...
        acc,eta,dt,P);

end

assert(~G.attached);
assert(M < 0);

fprintf('Test 3 - Excessive payload: PASSED\n');

%% TEST 4: Normal attachment

G.pressure = 0;
G.attached = false;

for k = 1:300

    [G,F,Fr,M,failed] = vacuum_gripper( ...
        G,true,true,true,payload, ...
        acc,eta,dt,P);

end

assert(G.attached);
assert(M >= 0);

fprintf('Test 4 - Normal attachment: PASSED\n');

% Save fully attached initial condition
G_attached = G;

%% TEST 5: Extreme acceleration

G = G_attached;

% Deliberately unrealistic stress-test acceleration
acc_extreme = [0;0;60];

[G,F,Fr,M,failed] = vacuum_gripper( ...
    G,true,true,false,payload, ...
    acc_extreme,eta,dt,P);

assert(~G.attached);
assert(failed);

fprintf('Test 5 - Extreme acceleration: PASSED\n');

%% TEST 6: Vacuum loss in flight

G = G_attached;

t = 0:dt:2;

pressure_log = zeros(size(t));
attached_log = zeros(size(t));
failure_log = zeros(size(t));
margin_log = zeros(size(t));
force_log = zeros(size(t));

for k = 1:length(t)

    % Simulate complete loss of vacuum supply
    [G,F,Fr,M,failed] = vacuum_gripper( ...
        G,false,G.attached,false,payload, ...
        acc,eta,dt,P);

    pressure_log(k) = G.pressure;
    attached_log(k) = G.attached;
    failure_log(k) = failed;
    margin_log(k) = M;
    force_log(k) = F;

end

assert(~G.attached);
assert(sum(failure_log) == 1);

failure_idx = find(failure_log,1);

fprintf('Test 6 - Vacuum loss: PASSED\n');

fprintf('Detected detachment time: %.4f s\n', ...
        t(failure_idx));

%% TEST 7: Safety reserve violation

G = G_attached;

% Load exceeds safety-factor criterion,
% but not the physical holding-force limit

acc_high = [0;0;12];

[G,F,Fr,M,failed] = vacuum_gripper( ...
    G,true,true,false,payload, ...
    acc_high,eta,dt,P);

assert(G.attached);
assert(M < 0);
assert(~failed);

fprintf('Test 7 - Safety reserve violation: PASSED\n');

%% TEST 8: Supported release

G = G_attached;

[G,F,Fr,M,failed] = vacuum_gripper( ...
    G,false,true,true,payload, ...
    acc,eta,dt,P);

assert(~G.attached);
assert(~failed);

fprintf('Test 8 - Supported release: PASSED\n');

fprintf('\nALL GRIPPER SAFETY TESTS PASSED.\n');

%% FIGURE 1: VACUUM LOSS RESPONSE

figure;

subplot(4,1,1);

plot(t,pressure_log/1000,'b', ...
     'LineWidth',1.5);

ylabel('Pressure (kPa)');
title('ANKA V3 - Vacuum Supply Failure');
grid on;

subplot(4,1,2);

plot(t,force_log,'b','LineWidth',1.5);

hold on;

plot(t,payload*P.g*ones(size(t)), ...
     'r--','LineWidth',1.5);

plot(t,P.safety_factor*payload*P.g ...
     *ones(size(t)),'k--','LineWidth',1.5);

ylabel('Force (N)');

legend('Available suction', ...
       'Physical load', ...
       'Design requirement');

grid on;

subplot(4,1,3);

plot(t,margin_log,'b','LineWidth',1.5);

hold on;

plot(t,zeros(size(t)),'k--');

ylabel('Margin (N)');
grid on;

subplot(4,1,4);

stairs(t,attached_log,'g', ...
       'LineWidth',1.5);

hold on;

stairs(t,failure_log,'r', ...
       'LineWidth',1.5);

ylabel('State');
xlabel('Time (s)');

legend('Attached','Failure');

ylim([-0.1,1.1]);

grid on;

