
clear;
clc;
close all;

addpath('models');

P = parameters();

% Numerical tolerance
tol = 1e-8;

% Initial state
X = zeros(12,1);
X(3) = 2;

% External disturbances
F_ext = zeros(3,1);
tau_ext = zeros(3,1);

% Zero applied torque
tau = zeros(3,1);

% Unloaded physical properties
[m, J, cog] = payload_model(0, 0, P);

fprintf('\n--- EXPERIMENT 3: 6-DOF VALIDATION ---\n\n');

%% TEST 3.1: Unloaded hover

T = m * P.g;

X_dot = quadcopter_dynamics( ...
    X, T, tau, m, J, F_ext, tau_ext, P);

fprintf('Test 3.1 - Unloaded hover\n');
fprintf('State derivative norm: %.10f\n', norm(X_dot));

assert(norm(X_dot) < tol);
fprintf('PASSED\n\n');

%% TEST 3.2: Loaded hover

payload_true = 0.3;

[m_loaded, J_loaded, cog_loaded] = ...
    payload_model(payload_true, 1, P);

T = m_loaded * P.g;

X_dot = quadcopter_dynamics( ...
    X, T, tau, m_loaded, J_loaded, ...
    F_ext, tau_ext, P);

fprintf('Test 3.2 - Loaded hover\n');
fprintf('Total mass: %.4f kg\n', m_loaded);
fprintf('Required thrust: %.4f N\n', T);
fprintf('CoG displacement: %.4f m\n', cog_loaded);
fprintf('Roll inertia: %.6f kg*m^2\n', J_loaded(1,1));
fprintf('State derivative norm: %.10f\n', norm(X_dot));

assert(norm(X_dot) < tol);
assert(abs(m_loaded - 1.5) < tol);
assert(abs(cog_loaded - 0.03) < tol);
assert(abs(J_loaded(1,1) - 0.0254) < tol);
fprintf('PASSED\n\n');

%% TEST 3.3: Free fall

T = 0;

X_dot = quadcopter_dynamics( ...
    X, T, tau, m, J, F_ext, tau_ext, P);

fprintf('Test 3.3 - Free fall\n');
fprintf('Vertical acceleration: %.4f m/s^2\n', ...
        X_dot(9));

assert(abs(X_dot(9) + P.g) < tol);
fprintf('PASSED\n\n');

%% TEST 3.4: Roll motion

T = m * P.g;

tau_roll = [0.1; 0; 0];

X_dot = quadcopter_dynamics( ...
    X, T, tau_roll, m, J, ...
    F_ext, tau_ext, P);

fprintf('Test 3.4 - Roll motion\n');
fprintf('Roll angular acceleration: %.4f rad/s^2\n', ...
        X_dot(10));

assert(abs(X_dot(10) - 0.1/P.Ix) < tol);
fprintf('PASSED\n\n');

%% TEST 3.5: Pitched flight

X_pitch = X;
X_pitch(5) = 10*pi/180;

T = m * P.g / cos(X_pitch(5));

X_dot = quadcopter_dynamics( ...
    X_pitch, T, tau, m, J, ...
    F_ext, tau_ext, P);

fprintf('Test 3.5 - Pitched flight\n');
fprintf('X acceleration: %.4f m/s^2\n', X_dot(7));
fprintf('Z acceleration: %.4f m/s^2\n', X_dot(9));

assert(abs(X_dot(7) - P.g*tan(X_pitch(5))) < tol);
assert(abs(X_dot(9)) < tol);
fprintf('PASSED\n\n');

%% TEST 3.6: Motor symmetry

omega_hover = sqrt(m * P.g / (4 * P.kf));

omega = omega_hover * ones(4,1);

[T_motor, tau_motor] = motor_model(omega, P);

fprintf('Test 3.6 - Motor symmetry\n');
fprintf('Motor speed: %.4f rad/s\n', omega_hover);
fprintf('Total thrust: %.4f N\n', T_motor);
fprintf('Torque norm: %.10f N*m\n', norm(tau_motor));

assert(abs(T_motor - m*P.g) < tol);
assert(norm(tau_motor) < tol);
fprintf('PASSED\n\n');

fprintf('ALL SIX TESTS PASSED SUCCESSFULLY.\n');

