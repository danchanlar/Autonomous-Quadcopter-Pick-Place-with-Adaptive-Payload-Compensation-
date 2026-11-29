
clear;
clc;
close all;

addpath('estimation');

P = parameters();

rng(1);

% Simulation time
dt = P.dt;
t = 0:dt:P.sim_time;
N = length(t);

% Unknown payload mass
payload_true = 0.3;

% Initial estimator values
m_hat = P.m_hat_initial;
P_cov = P.RLS_P0;

% Data storage
mass_true = zeros(1, N);
mass_estimated = zeros(1, N);
payload_estimated = zeros(1, N);
mass_error = zeros(1, N);

% Measurement noise
noise_std = 0.05;

for k = 1:N

    % Actual mass of the system
    if t(k) >= 6 && t(k) < 23
        m_true = P.mass + payload_true;
    else
        m_true = P.mass;
    end

    % Simulated applied thrust
    T = P.mass * P.g;

    % Actual vertical acceleration
    az = T / m_true - P.g;

    % Simulated acceleration measurement
    az_measured = az + noise_std * randn();

    % Level flight orientation
    phi = 0;
    theta = 0;

    % Estimate unknown mass
    [m_hat, P_cov] = mass_estimator_rls( ...
        T, az_measured, phi, theta, ...
        m_hat, P_cov, P);

    % Store results
    mass_true(k) = m_true;
    mass_estimated(k) = m_hat;

    payload_estimated(k) = m_hat - P.mass;

    mass_error(k) = m_true - m_hat;

end

% Plot total mass
figure;

subplot(3,1,1);
plot(t, mass_true, 'b', 'LineWidth', 2);
hold on;
plot(t, mass_estimated, 'r--', 'LineWidth', 1.5);
ylabel('Mass (kg)');
title('RLS Online Mass Estimation');
legend('Actual mass', 'Estimated mass');
grid on;

% Plot estimated payload
subplot(3,1,2);
plot(t, mass_true - P.mass, 'b', 'LineWidth', 2);
hold on;
plot(t, payload_estimated, 'r--', 'LineWidth', 1.5);
ylabel('Payload (kg)');
legend('Actual payload', 'Estimated payload');
grid on;

% Plot estimation error
subplot(3,1,3);
plot(t, mass_error, 'k', 'LineWidth', 1.5);
xlabel('Time (s)');
ylabel('Error (kg)');
grid on;

% Evaluation metric
RMSE = sqrt(mean(mass_error.^2));

fprintf('Mass estimation RMSE: %.6f kg\n', RMSE);

