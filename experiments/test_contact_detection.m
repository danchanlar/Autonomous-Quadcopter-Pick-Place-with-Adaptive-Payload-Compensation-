
clear;
clc;
close all;

addpath('models');

P = parameters();

% Stationary payload top surface
object_top = [2; 1; 0.9];

% Ideal contact state
X = zeros(12,1);

X(1:3) = object_top ...
         + [0; 0; P.cup_offset];

fprintf('\n--- EXPERIMENT 10.1 ---\n');
fprintf('GEOMETRIC CONTACT VALIDATION\n\n');

%% TEST 1: Correct contact

[contact, D] = contact_detection( ...
    X, object_top, P);

assert(contact);

fprintf('Test 1 - Correct contact: PASSED\n');

%% TEST 2: Horizontal misalignment

X_bad = X;

X_bad(1) = X_bad(1) + 0.05;

[contact, D] = contact_detection( ...
    X_bad, object_top, P);

assert(~contact);
assert(~D.position_ok);

fprintf('Test 2 - Horizontal misalignment: PASSED\n');

%% TEST 3: Excessive vertical gap

X_bad = X;

X_bad(3) = X_bad(3) + 0.10;

[contact, D] = contact_detection( ...
    X_bad, object_top, P);

assert(~contact);
assert(~D.position_ok);

fprintf('Test 3 - Vertical separation: PASSED\n');

%% TEST 4: Excessive approach velocity

X_bad = X;

X_bad(9) = -0.20;

[contact, D] = contact_detection( ...
    X_bad, object_top, P);

assert(~contact);
assert(~D.velocity_ok);

fprintf('Test 4 - Excessive velocity: PASSED\n');

%% TEST 5: Excessive inclination

X_bad = X;

X_bad(4) = 12*pi/180;

[contact, D] = contact_detection( ...
    X_bad, object_top, P);

assert(~contact);
assert(~D.angle_ok);

fprintf('Test 5 - Excessive inclination: PASSED\n');

%% TEST 6: Acceptable small position errors

X_good = X;

X_good(1) = X_good(1) + 0.005;
X_good(2) = X_good(2) - 0.005;
X_good(3) = X_good(3) + 0.005;

[contact, D] = contact_detection( ...
    X_good, object_top, P);

assert(contact);

fprintf('Test 6 - Small position errors: PASSED\n');

%% TEST 7: Excessive rotational velocity

X_bad = X;

X_bad(10) = 1.0;

[contact, D] = contact_detection( ...
    X_bad, object_top, P);

assert(~contact);
assert(~D.velocity_ok);

fprintf('Test 7 - Rotational velocity: PASSED\n');

fprintf('\nALL CONTACT DETECTION TESTS PASSED.\n');

