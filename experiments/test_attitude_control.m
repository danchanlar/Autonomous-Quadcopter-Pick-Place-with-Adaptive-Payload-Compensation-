
clear;
clc;
close all;

addpath('models');
addpath('controllers');

P = parameters();

% Simulation time
dt = P.dt;
t = 0:dt:10;
N = length(t);

% Unloaded quadcopter
[m, J, cog] = payload_model(0, 0, P);

% Known unloaded dynamic properties
m_hat = P.mass;
J_hat = P.J;

% State storage
X = zeros(12,N);

% Initial altitude
X(3,1) = 2;

% Initial orientation errors
X(4:6,1) = [12; -10; 20] * pi/180;

% Desired altitude
z_ref = 2;

% Data storage
eta_ref_log = zeros(3,N);
motor_speeds = zeros(4,N);
torque_log = zeros(3,N);
thrust_log = zeros(1,N);
saturation_log = zeros(1,N);

% External disturbances
F_ext = zeros(3,1);
tau_ext = zeros(3,1);

for k = 1:N

    % Desired orientation
    if t(k) >= 3 && t(k) < 7

        eta_ref = [8; -6; 15] * pi/180;

    else

        eta_ref = zeros(3,1);

    end

    % Current state
    eta = X(4:6,k);
    omega_body = X(10:12,k);

    z = X(3,k);
    vz = X(9,k);

    % Attitude control
    tau_desired = attitude_controller( ...
        eta, omega_body, eta_ref, J_hat, P);

    % Altitude control
    az_cmd = P.Kp_z * (z_ref-z) ...
             - P.Kd_z * vz;

    % Compensate for roll and pitch
    tilt_factor = cos(eta(1)) * cos(eta(2));

    T_desired = m_hat * (P.g + az_cmd) ...
                / max(tilt_factor, 0.2);

    T_desired = max(P.Tmin, ...
                    min(T_desired, P.Tmax));

    % Motor allocation
    [omega_motors, saturated] = ...
        motor_allocation(T_desired, tau_desired, P);

    % Achieved thrust and torques
    [T_actual, tau_actual] = ...
        motor_model(omega_motors, P);

    % Nonlinear 6-DOF dynamics
    X_dot = quadcopter_dynamics( ...
        X(:,k), T_actual, tau_actual, ...
        m, J, F_ext, tau_ext, P);

    % Store data
    eta_ref_log(:,k) = eta_ref;
    motor_speeds(:,k) = omega_motors;
    torque_log(:,k) = tau_actual;
    thrust_log(k) = T_actual;
    saturation_log(k) = saturated;

    % Numerical integration
    if k < N

        X(:,k+1) = X(:,k) + X_dot * dt;

    end

end

% Convert orientation to degrees
angles_deg = X(4:6,:) * 180/pi;
ref_deg = eta_ref_log * 180/pi;

% Orientation tracking errors
angle_error = ref_deg - angles_deg;

% Evaluation metrics
angle_RMSE = sqrt(mean(angle_error.^2,2));

altitude_error = z_ref - X(3,:);

altitude_RMSE = sqrt(mean(altitude_error.^2));

% Numerical results
fprintf('\n--- EXPERIMENT 6 RESULTS ---\n');

fprintf('Roll RMSE: %.6f deg\n', angle_RMSE(1));
fprintf('Pitch RMSE: %.6f deg\n', angle_RMSE(2));
fprintf('Yaw RMSE: %.6f deg\n', angle_RMSE(3));

fprintf('Final roll: %.6f deg\n', angles_deg(1,end));
fprintf('Final pitch: %.6f deg\n', angles_deg(2,end));
fprintf('Final yaw: %.6f deg\n', angles_deg(3,end));

fprintf('Final altitude: %.6f m\n', X(3,end));
fprintf('Altitude RMSE: %.6f m\n', altitude_RMSE);

fprintf('Motor saturation samples: %d\n', ...
        sum(saturation_log));

% Figure 1: Orientation tracking
figure;

angle_names = {'Roll', 'Pitch', 'Yaw'};

for i = 1:3

    subplot(3,1,i);

    plot(t, ref_deg(i,:), 'k--', ...
         'LineWidth', 1.5);

    hold on;

    plot(t, angles_deg(i,:), 'b', ...
         'LineWidth', 1.5);

    ylabel([angle_names{i}, ' (deg)']);
    legend('Desired', 'Actual');
    grid on;

end

xlabel('Time (s)');

% Figure 2: Motor speeds and control inputs
figure;

subplot(3,1,1);

plot(t, motor_speeds', 'LineWidth', 1.5);
ylabel('Speed (rad/s)');
legend('Motor 1', 'Motor 2', 'Motor 3', 'Motor 4');
title('Individual Motor Responses');
grid on;

subplot(3,1,2);

plot(t, torque_log', 'LineWidth', 1.5);
ylabel('Torque (N*m)');
legend('Roll', 'Pitch', 'Yaw');
grid on;

subplot(3,1,3);

plot(t, thrust_log, 'LineWidth', 1.5);
ylabel('Thrust (N)');
xlabel('Time (s)');
grid on;

% Figure 3: Altitude and angular velocities
figure;

subplot(2,1,1);

plot(t, X(3,:), 'b', 'LineWidth', 1.5);
hold on;

plot(t, z_ref*ones(1,N), 'k--');
ylabel('Altitude (m)');
legend('Actual', 'Desired');
grid on;

subplot(2,1,2);

plot(t, X(10:12,:)', 'LineWidth', 1.5);
ylabel('Angular velocity (rad/s)');
xlabel('Time (s)');
legend('p', 'q', 'r');
grid on;

