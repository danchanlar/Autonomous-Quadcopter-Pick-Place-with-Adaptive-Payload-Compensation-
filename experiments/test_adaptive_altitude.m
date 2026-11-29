
clear;
clc;
close all;

addpath('estimation');
addpath('controllers');
addpath('models');

P = parameters();

rng(1);

% Simulation time
dt = P.dt;
t = 0:dt:P.sim_time;
N = length(t);

% Desired flight state
z_ref = 2;
vz_ref = 0;
az_ref = 0;

% Unknown payload
payload_true = 0.3;

% Payload event times
t_pickup = 6;
t_release = 23;

% Measurement noise
noise_std = 0.05;
noise = noise_std * randn(1, N);

% Initial mass estimator
m_hat = P.m_hat_initial;
P_cov = P.RLS_P0;

% Adaptive controller states
z_adaptive = zeros(1, N);
vz_adaptive = zeros(1, N);
T_adaptive = zeros(1, N);

% Fixed-mass controller states
z_fixed = zeros(1, N);
vz_fixed = zeros(1, N);
T_fixed = zeros(1, N);

% Mass data
mass_true = zeros(1, N);
mass_estimated = zeros(1, N);

% Start at the desired hovering altitude
z_adaptive(1) = z_ref;
z_fixed(1) = z_ref;

for k = 1:N

    % Actual system mass
    if t(k) >= t_pickup && t(k) < t_release
        m_true = P.mass + payload_true;
    else
        m_true = P.mass;
    end

    % No external disturbance initially
    F_ext = 0;

    % Adaptive controller
    T_adaptive(k) = adaptive_altitude_controller( ...
        z_adaptive(k), vz_adaptive(k), ...
        z_ref, vz_ref, az_ref, m_hat, P);

    % Conventional fixed-mass controller
    T_fixed(k) = adaptive_altitude_controller( ...
        z_fixed(k), vz_fixed(k), ...
        z_ref, vz_ref, az_ref, P.mass, P);

    % Actual vertical acceleration
    az_adaptive = vertical_dynamics( ...
        T_adaptive(k), m_true, F_ext, P);

    az_fixed = vertical_dynamics( ...
        T_fixed(k), m_true, F_ext, P);

    % Simulated acceleration measurement
    az_measured = az_adaptive + noise(k);

    % Online RLS mass estimation
    [m_hat, P_cov] = mass_estimator_rls( ...
        T_adaptive(k), az_measured, ...
        0, 0, m_hat, P_cov, P);

    % Store mass data
    mass_true(k) = m_true;
    mass_estimated(k) = m_hat;

    % Numerical integration
    if k < N

        vz_adaptive(k+1) = vz_adaptive(k) ...
                          + az_adaptive * dt;

        z_adaptive(k+1) = z_adaptive(k) ...
                         + vz_adaptive(k+1) * dt;

        vz_fixed(k+1) = vz_fixed(k) ...
                       + az_fixed * dt;

        z_fixed(k+1) = z_fixed(k) ...
                      + vz_fixed(k+1) * dt;

    end

end

% Tracking errors
error_adaptive = z_ref - z_adaptive;
error_fixed = z_ref - z_fixed;
error_mass = mass_true - mass_estimated;

% Evaluation metrics
RMSE_adaptive = sqrt(mean(error_adaptive.^2));
RMSE_fixed = sqrt(mean(error_fixed.^2));
RMSE_mass = sqrt(mean(error_mass.^2));

max_error_adaptive = max(abs(error_adaptive));
max_error_fixed = max(abs(error_fixed));

improvement = 100 * ...
    (RMSE_fixed - RMSE_adaptive) / RMSE_fixed;

% Display numerical results
fprintf('\n--- EXPERIMENT 2 RESULTS ---\n');

fprintf('Fixed PD altitude RMSE: %.6f m\n', ...
        RMSE_fixed);

fprintf('Adaptive PD altitude RMSE: %.6f m\n', ...
        RMSE_adaptive);

fprintf('Mass estimation RMSE: %.6f kg\n', ...
        RMSE_mass);

fprintf('Fixed PD maximum error: %.6f m\n', ...
        max_error_fixed);

fprintf('Adaptive PD maximum error: %.6f m\n', ...
        max_error_adaptive);

fprintf('RMSE improvement: %.2f %%\n', ...
        improvement);

% Visualisation
figure;

subplot(4,1,1);
plot(t, z_ref * ones(1,N), 'k--', ...
     'LineWidth', 1.2);
hold on;
plot(t, z_fixed, 'r', 'LineWidth', 1.5);
plot(t, z_adaptive, 'b', 'LineWidth', 1.5);
title('Adaptive Altitude Control');
ylabel('Altitude (m)');
legend('Desired', 'Fixed PD', 'Adaptive PD');
grid on;

subplot(4,1,2);
plot(t, mass_true, 'b', 'LineWidth', 2);
hold on;
plot(t, mass_estimated, 'r--', ...
     'LineWidth', 1.5);
ylabel('Mass (kg)');
legend('Actual', 'Estimated');
grid on;

subplot(4,1,3);
plot(t, T_fixed, 'r', 'LineWidth', 1.5);
hold on;
plot(t, T_adaptive, 'b', 'LineWidth', 1.5);
ylabel('Thrust (N)');
legend('Fixed PD', 'Adaptive PD');
grid on;

subplot(4,1,4);
plot(t, error_fixed, 'r', 'LineWidth', 1.5);
hold on;
plot(t, error_adaptive, 'b', ...
     'LineWidth', 1.5);
ylabel('Error (m)');
xlabel('Time (s)');
legend('Fixed PD', 'Adaptive PD');
grid on;

