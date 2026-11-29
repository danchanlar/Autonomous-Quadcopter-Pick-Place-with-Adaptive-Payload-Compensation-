
clear;
clc;
close all;

addpath('models');
addpath('controllers');
addpath('estimation');
addpath('mission');

P = parameters();
% Revised vertical acceleration limit
P.max_acc_z = 5.0;

rng(1);

% Simulation parameters
dt = P.dt;
t = 0:dt:60;
N = length(t);

% Unknown payload - physical simulation only
payload_true = 0.4;

t_pickup = 12;
t_release = 44;

% Initial RLS estimator
m_hat = P.m_hat_initial;
P_cov = P.RLS_P0;

% Acceleration measurement noise
noise_std = 0.05;
noise = noise_std * randn(1,N);

% Initial states
X = zeros(12,N);
X(3,1) = 2;

% Fixed-mass baseline
X_fixed = X;

% Desired motion parameters
vel_ref = zeros(3,1);
acc_ref = zeros(3,1);
yaw_ref = 0;

% External disturbances
F_ext = zeros(3,1);
tau_ext = zeros(3,1);

% Data storage
pos_ref_log = zeros(3,N);
eta_ref_log = zeros(3,N);

mass_true_log = zeros(1,N);
mass_hat_log = zeros(1,N);

inertia_true_log = zeros(3,N);
inertia_hat_log = zeros(3,N);

motor_log = zeros(4,N);
thrust_log = zeros(1,N);
thrust_fixed_log = zeros(1,N);

sat_log = zeros(1,N);
sat_fixed_log = zeros(1,N);
attached_log = zeros(1,N);

for k = 1:N

    %% SMOOTH MISSION REFERENCES

    [pos_ref, vel_ref, acc_ref, yaw_ref] = mission_reference(t(k));

    %% PHYSICAL PAYLOAD STATE

    attached = (t(k) >= t_pickup) ...
               && (t(k) < t_release);

    [m_true, J_true, cog] = ...
        payload_model(payload_true, attached, P);

    %% ADAPTIVE CONTROLLER

    % Estimate inertia from estimated mass
    J_hat = inertia_estimator(m_hat, P);

    % Outer position controller
    [T_des, eta_ref] = position_controller( ...
        X(:,k), pos_ref, vel_ref, ...
        acc_ref, yaw_ref, m_hat, P);

    % Inner attitude controller
    tau_des = attitude_controller( ...
        X(4:6,k), X(10:12,k), ...
        eta_ref, J_hat, P);

    % Motor allocation
    [omega_motors, saturated] = ...
        motor_allocation(T_des, tau_des, P);

    % Achieved thrust and torques
    [T_actual, tau_actual] = ...
        motor_model(omega_motors, P);

    % Actual physical dynamics
    X_dot = quadcopter_dynamics( ...
        X(:,k), T_actual, tau_actual, ...
        m_true, J_true, F_ext, tau_ext, P);

    %% FIXED-MASS BASELINE CONTROLLER

    [T_des_fixed, eta_ref_fixed] = ...
        position_controller( ...
        X_fixed(:,k), pos_ref, vel_ref, ...
        acc_ref, yaw_ref, P.mass, P);

    tau_des_fixed = attitude_controller( ...
        X_fixed(4:6,k), X_fixed(10:12,k), ...
        eta_ref_fixed, P.J, P);

    [omega_fixed, saturated_fixed] = ...
        motor_allocation( ...
        T_des_fixed, tau_des_fixed, P);

    [T_actual_fixed, tau_actual_fixed] = ...
        motor_model(omega_fixed, P);

    X_dot_fixed = quadcopter_dynamics( ...
        X_fixed(:,k), ...
        T_actual_fixed, tau_actual_fixed, ...
        m_true, J_true, F_ext, tau_ext, P);

    %% DATA STORAGE

    pos_ref_log(:,k) = pos_ref;
    eta_ref_log(:,k) = eta_ref;

    mass_true_log(k) = m_true;
    mass_hat_log(k) = m_hat;

    inertia_true_log(:,k) = diag(J_true);
    inertia_hat_log(:,k) = diag(J_hat);

    motor_log(:,k) = omega_motors;
    thrust_log(k) = T_actual;
    thrust_fixed_log(k) = T_actual_fixed;

    sat_log(k) = saturated;
    sat_fixed_log(k) = saturated_fixed;
    attached_log(k) = attached;

    %% VIRTUAL ACCELERATION MEASUREMENT

    az_measured = X_dot(9) + noise(k);

    phi = X(4,k);
    theta = X(5,k);

    %% ONLINE RLS ESTIMATION

    [m_hat, P_cov] = mass_estimator_rls( ...
        T_actual, az_measured, ...
        phi, theta, m_hat, P_cov, P);

    %% NUMERICAL INTEGRATION

    if k < N

        X(:,k+1) = X(:,k) + dt*X_dot;

        X_fixed(:,k+1) = X_fixed(:,k) ...
                         + dt*X_dot_fixed;

    end

end

%% PERFORMANCE EVALUATION

error_adaptive = pos_ref_log - X(1:3,:);
error_fixed = pos_ref_log - X_fixed(1:3,:);

RMSE_adaptive = sqrt(mean(error_adaptive.^2,2));
RMSE_fixed = sqrt(mean(error_fixed.^2,2));

RMSE_3D_adaptive = sqrt(mean( ...
    sum(error_adaptive.^2,1)));

RMSE_3D_fixed = sqrt(mean( ...
    sum(error_fixed.^2,1)));

RMSE_mass = sqrt(mean( ...
    (mass_true_log-mass_hat_log).^2));

RMSE_inertia = sqrt(mean( ...
    (inertia_true_log-inertia_hat_log).^2,2));

improvement_3D = 100 * ...
    (RMSE_3D_fixed-RMSE_3D_adaptive) ...
    / RMSE_3D_fixed;

improvement_z = 100 * ...
    (RMSE_fixed(3)-RMSE_adaptive(3)) ...
    / RMSE_fixed(3);

% Loaded steady-state evaluation
% During the transport hover interval
idx_loaded = (t >= 32) & (t < 36);

loaded_error_adaptive = sqrt(mean( ...
    error_adaptive(3,idx_loaded).^2));

loaded_error_fixed = sqrt(mean( ...
    error_fixed(3,idx_loaded).^2));

%% NUMERICAL RESULTS

fprintf('\n--- EXPERIMENT 8 RESULTS ---\n\n');

fprintf('Unknown payload: %.4f kg\n', payload_true);

fprintf('\nADAPTIVE CONTROLLER\n');

fprintf('X RMSE: %.6f m\n', RMSE_adaptive(1));
fprintf('Y RMSE: %.6f m\n', RMSE_adaptive(2));
fprintf('Z RMSE: %.6f m\n', RMSE_adaptive(3));

fprintf('3D RMSE: %.6f m\n', RMSE_3D_adaptive);

fprintf('\nFIXED-MASS CONTROLLER\n');

fprintf('X RMSE: %.6f m\n', RMSE_fixed(1));
fprintf('Y RMSE: %.6f m\n', RMSE_fixed(2));
fprintf('Z RMSE: %.6f m\n', RMSE_fixed(3));

fprintf('3D RMSE: %.6f m\n', RMSE_3D_fixed);

fprintf('\nESTIMATION PERFORMANCE\n');

fprintf('Mass RMSE: %.6f kg\n', RMSE_mass);

fprintf('Roll inertia RMSE: %.8f kg*m^2\n', ...
        RMSE_inertia(1));

fprintf('Pitch inertia RMSE: %.8f kg*m^2\n', ...
        RMSE_inertia(2));

fprintf('\nCONTROLLER COMPARISON\n');

fprintf('3D RMSE improvement: %.2f %%\n', ...
        improvement_3D);

fprintf('Altitude RMSE improvement: %.2f %%\n', ...
        improvement_z);

fprintf('Loaded altitude RMSE - Adaptive: %.6f m\n', ...
        loaded_error_adaptive);

fprintf('Loaded altitude RMSE - Fixed: %.6f m\n', ...
        loaded_error_fixed);

fprintf('\nFINAL STATE\n');

fprintf('Final X: %.6f m\n', X(1,end));
fprintf('Final Y: %.6f m\n', X(2,end));
fprintf('Final Z: %.6f m\n', X(3,end));

fprintf('Final position error: %.6f m\n', ...
        norm(error_adaptive(:,end)));

fprintf('Final velocity norm: %.6f m/s\n', ...
        norm(X(7:9,end)));

fprintf('Final estimated mass: %.6f kg\n', ...
        mass_hat_log(end));

fprintf('Adaptive saturation samples: %d\n', ...
        sum(sat_log));

fprintf('Fixed saturation samples: %d\n', ...
        sum(sat_fixed_log));

fprintf('\n--- ADDITIONAL PERFORMANCE METRICS ---\n');

fprintf('Adaptive minimum altitude: %.6f m\n', ...
        min(X(3,:)));

fprintf('Fixed minimum altitude: %.6f m\n', ...
        min(X_fixed(3,:)));

fprintf('Adaptive maximum altitude error: %.6f m\n', ...
        max(abs(error_adaptive(3,:))));

fprintf('Fixed maximum altitude error: %.6f m\n', ...
        max(abs(error_fixed(3,:))));

fprintf('Maximum adaptive motor speed: %.6f rad/s\n', ...
        max(motor_log(:)));

fprintf('Adaptive ground violation samples: %d\n', ...
        sum(X(3,:) < 0));

fprintf('Fixed ground violation samples: %d\n', ...
        sum(X_fixed(3,:) < 0));

fprintf('Loaded steady-state mass error: %.6f kg\n', ...
        sqrt(mean((mass_true_log(idx_loaded) ...
                   - mass_hat_log(idx_loaded)).^2)));

fprintf('Final mass estimation error: %.6f kg\n', ...
        abs(mass_true_log(end)-mass_hat_log(end)));

fprintf('\n--- SMOOTH TRAJECTORY METRICS ---\n');

% Actual drone velocity
actual_speed = sqrt(sum(X(7:9,:).^2,1));

fprintf('Maximum flight speed: %.6f m/s\n', ...
        max(actual_speed));

fprintf('Maximum thrust: %.6f N\n', ...
        max(thrust_log));

fprintf('Minimum thrust: %.6f N\n', ...
        min(thrust_log));

fprintf('Maximum roll angle: %.6f deg\n', ...
        max(abs(X(4,:)))*180/pi);

fprintf('Maximum pitch angle: %.6f deg\n', ...
        max(abs(X(5,:)))*180/pi);

% Thrust rate
thrust_rate = diff(thrust_log)/dt;

fprintf('Maximum thrust rate: %.6f N/s\n', ...
        max(abs(thrust_rate)));

fprintf('RMS thrust rate: %.6f N/s\n', ...
        sqrt(mean(thrust_rate.^2)));

% Motor speed rate
motor_rate = diff(motor_log,1,2)/dt;

fprintf('Maximum motor speed rate: %.6f rad/s^2\n', ...
        max(abs(motor_rate(:))));

%% FIGURE 1: 3D TRAJECTORY

figure;

plot3(X(1,:), X(2,:), X(3,:), ...
      'b', 'LineWidth', 2);

hold on;

plot3(X_fixed(1,:), ...
      X_fixed(2,:), ...
      X_fixed(3,:), ...
      'r--', 'LineWidth', 1.5);

waypoints = [0, 2, 2, 5, 5, 0;
             0, 1, 1, -2, -2, 0;
             2, 1, 3, 3, 1, 2];

plot3(waypoints(1,:), ...
      waypoints(2,:), ...
      waypoints(3,:), ...
      'ko', 'MarkerSize', 7, ...
      'LineWidth', 2);

xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');

title('ANKA V3 - Adaptive 3D Flight');

legend('Adaptive', 'Fixed mass', 'Waypoints');

grid on;
view(3);

%% FIGURE 2: POSITION TRACKING

figure;

names = {'X', 'Y', 'Z'};

for i = 1:3

    subplot(3,1,i);

    plot(t, pos_ref_log(i,:), ...
         'k--', 'LineWidth', 1.5);

    hold on;

    plot(t, X(i,:), ...
         'b', 'LineWidth', 1.5);

    plot(t, X_fixed(i,:), ...
         'r', 'LineWidth', 1.2);

    ylabel([names{i}, ' (m)']);

    legend('Desired', 'Adaptive', 'Fixed mass');

    grid on;

end

xlabel('Time (s)');

%% FIGURE 3: MASS AND INERTIA ESTIMATION

figure;

subplot(3,1,1);

plot(t, mass_true_log, ...
     'b', 'LineWidth', 2);

hold on;

plot(t, mass_hat_log, ...
     'r--', 'LineWidth', 1.5);

title('Online Mass and Inertia Estimation');

ylabel('Mass (kg)');

legend('Actual', 'Estimated');

grid on;

subplot(3,1,2);

plot(t, inertia_true_log(1,:), ...
     'b', 'LineWidth', 2);

hold on;

plot(t, inertia_hat_log(1,:), ...
     'r--', 'LineWidth', 1.5);

ylabel('Ix (kg*m^2)');

legend('Actual', 'Estimated');

grid on;

subplot(3,1,3);

plot(t, inertia_true_log(2,:), ...
     'b', 'LineWidth', 2);

hold on;

plot(t, inertia_hat_log(2,:), ...
     'r--', 'LineWidth', 1.5);

ylabel('Iy (kg*m^2)');
xlabel('Time (s)');

legend('Actual', 'Estimated');

grid on;

%% FIGURE 4: ATTITUDE CONTROL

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

%% FIGURE 5: MOTORS AND THRUST

figure;

subplot(3,1,1);

plot(t, motor_log', 'LineWidth', 1.5);

ylabel('Motor speed (rad/s)');

legend('M1', 'M2', 'M3', 'M4');

grid on;

subplot(3,1,2);

plot(t, thrust_log, ...
     'b', 'LineWidth', 1.5);

hold on;

plot(t, thrust_fixed_log, ...
     'r--', 'LineWidth', 1.5);

ylabel('Thrust (N)');

legend('Adaptive', 'Fixed mass');

grid on;

subplot(3,1,3);

stairs(t, attached_log, ...
       'k', 'LineWidth', 1.5);

ylabel('Payload attached');

xlabel('Time (s)');

ylim([-0.1, 1.1]);

grid on;

%% FIGURE 6: CONTROLLER COMPARISON

figure;

subplot(2,1,1);

plot(t, error_adaptive(3,:), ...
     'b', 'LineWidth', 1.5);

hold on;

plot(t, error_fixed(3,:), ...
     'r', 'LineWidth', 1.5);

ylabel('Altitude error (m)');

legend('Adaptive', 'Fixed mass');

title('Adaptive Controller Performance');

grid on;

subplot(2,1,2);

plot(t, sqrt(sum(error_adaptive.^2,1)), ...
     'b', 'LineWidth', 1.5);

hold on;

plot(t, sqrt(sum(error_fixed.^2,1)), ...
     'r', 'LineWidth', 1.5);

ylabel('3D position error (m)');

xlabel('Time (s)');

legend('Adaptive', 'Fixed mass');

grid on;

