function results = run_mission_retries( ...
    payload_true, noise_std, seed, ...
    show_plots, wind_amplitude, fault_case)

    if nargin < 6, fault_case = 0; end
    assert(isscalar(fault_case) && any(fault_case == 0:4));
    mode = 6;

    if nargin < 6, mode = 6; end
    assert(isscalar(mode) && any(mode == 1:6));
    if nargin < 5
        wind_amplitude = 0;
    end

    assert(isscalar(wind_amplitude));
    assert(isfinite(wind_amplitude));
    assert(wind_amplitude >= 0);

project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(project_root);
addpath(fullfile(project_root,'models'));
addpath(fullfile(project_root,'controllers'));
addpath(fullfile(project_root,'estimation'));
addpath(fullfile(project_root,'mission'));

P = parameters();

% Horizontal disturbance observer parameters
P.dob_tau = 0.08;
labels = {'Fixed XYZ PID','Adaptive XYZ PID','Adaptive PD V3', ...
          'Adaptive XY PID V4','DOB V5','Tuned DOB V5.1'};
use_dob = mode >= 5;
use_pid = any(mode == [1,2,4]);
P.Ki_pos = [1;1;2];
P.integral_limit = [1.8;1.8;2.5];
if mode == 4
    P.Ki_pos = [1;1;0];
    P.integral_limit = [1.8;1.8;0];
end
if mode == 6
    P.dob_tau = 0.04;
    P.Kp_pos(1:2) = 1.5*P.Kp_pos(1:2);
    P.Kd_pos(1:2) = 1.5*P.Kd_pos(1:2);
end
m_nominal = 1.2;
J_nominal = inertia_estimator(m_nominal,P);
P.dob_force_max = 3.0;
P.dob_acc_max = 2.5;

% Vertical acceleration limit
P.max_acc_z = 5.0;

% Noise-tolerant mass stability parameters
P.mass_window_time = 1.0;
P.mass_mean_tol = 0.01;
P.mass_std_tol = 0.025;

rng(seed);

%% SIMULATION PARAMETERS

dt = P.dt;

if fault_case == 0
    t = 0:dt:120;
else
    t = 0:dt:180; % Allow time for two bounded retries.
end


N = length(t);


% Estimator initial conditions
m_hat = P.m_hat_initial;
P_cov = P.RLS_P0;

% Acceleration sensor noise
% Preserve the original random sequence for the first 120 s.
N0 = numel(0:dt:120);
noise = noise_std*randn(1,N0);
noise_xy = noise_std*randn(2,N0);
noise = [noise, noise_std*randn(1,N-N0)];
noise_xy = [noise_xy, noise_std*randn(2,N-N0)];

%% INITIAL PHYSICAL STATE

X = zeros(12,1);

X(1:3) = P.home;

% Initial unloaded properties
[m_true,J_true,cog_shift] = ...
    payload_model(payload_true,false,P);

% Gripper initial conditions
G.pressure = 0;
G.attached = false;

% Object delivery status
delivered = false;

% Fault indicator
failed = false;

% Previous acceleration
acc_prev = zeros(3,1);

% External disturbances
F_ext = zeros(3,1);
tau_ext = zeros(3,1);

%% INITIAL MISSION STATE

M.state = 'HOVER';
M.t_enter = 0;

M.start = P.home;
M.target = P.home;

M.duration = 0;
M.settle = 0;
M.reason = '';

%% LOGGING

wind_log = zeros(3,N);

X_log = zeros(12,N);

pos_ref_log = zeros(3,N);
eta_ref_log = zeros(3,N);

mass_true_log = zeros(1,N);
mass_hat_log = zeros(1,N);

inertia_true_log = zeros(3,N);
inertia_hat_log = zeros(3,N);

pressure_log = zeros(1,N);
force_log = zeros(1,N);
margin_log = zeros(1,N);

attached_log = zeros(1,N);
pump_log = zeros(1,N);
contact_log = zeros(1,N);
supported_log = zeros(1,N);

motor_log = zeros(4,N);
thrust_log = zeros(1,N);

sat_log = zeros(1,N);
failure_log = zeros(1,N);

object_log = zeros(3,N);

state_log = cell(1,N);

% Initial object centre position
object_center = P.pickup_top ...
    - [0;0;P.object_height/2];

% Event times
attachment_time = NaN;
release_time = NaN;

last_k = N;
fault_time = NaN; detection_time = NaN;
initial_reason = ''; recovery_target = zeros(3,1);
recovery_start = NaN; stable_time = 0;
recovery_log = false(1,N);
fault_log = false(1,N);
loss_occurred = false;
recovery_status = 'NOT_REQUIRED';
max_retries = 2;
retry_count = 0; attempt_count = 0;
retry_times = []; attempt_times = [];
retry_fail_times = []; retry_fail_reasons = {};
descent_template = [];
retry_start = zeros(3,1); retry_target = zeros(3,1);
retry_t0 = NaN; retry_duration = 3; retry_settle = 0;
retry_log = zeros(1,N); attempt_log = zeros(1,N);
retry_fault_active = false(1,N);

fprintf('\n--- ANKA V3 AUTONOMOUS MISSION ---\n');

fprintf('t = %6.2f s: HOVER\n',0);

%% DISTURBANCE OBSERVER INITIALISATION
F_hat = zeros(3,1);
dob_estimate_log = zeros(3,N);
dob_raw_log = zeros(3,N);
dob_used_log = zeros(3,N);
dob_compensation_log = zeros(3,N);

I_pos = zeros(3,1);
motor_saturated_prev = false;
control_mass_log = zeros(1,N);
integral_acc_log = zeros(3,N);

%% MAIN SIMULATION LOOP

for k = 1:N

    tk = t(k);

    %% 1. BODY-ORIGIN MEASUREMENT

    X_body = cog_to_body_state(X,cog_shift);

    eta = X_body(4:6);

    R = rotation_matrix(eta(1),eta(2),eta(3));

    %% 2. CONTACT AND SUPPORT DETECTION

    [pickup_contact,D_pickup] = ...
        contact_detection( ...
            X_body,P.pickup_top,P);

    [delivery_contact,D_delivery] = ...
        contact_detection( ...
            X_body,P.delivery_top,P);

    if G.attached

        % Contact remains while rigidly attached
        contact = true;

        % Payload is at a supporting platform
        supported = pickup_contact ...
                    || delivery_contact;

    elseif delivered

        contact = delivery_contact;
        supported = delivery_contact;

    else

        contact = pickup_contact;
        supported = pickup_contact;

    end


    % 1: temporary contact, 2: permanent contact.
    % 3: temporary pump, 4: permanent pump.
    contact_fault = fault_case == 2 || (fault_case == 1 && retry_count == 0);
    pump_fault = fault_case == 4 || (fault_case == 3 && retry_count == 0);
    blocked_contact = contact_fault && ~G.attached && ~delivered && ...
            any(strcmp(M.state,{'DESCEND_PICKUP','GRIP'}));
    if blocked_contact
        contact = false; supported = false;
        if isnan(fault_time), fault_time = tk; end
    end

    %% 3. NOISE-TOLERANT MASS ESTIMATE STABILITY

    window = max(1,round(P.mass_window_time/dt));

    mass_stable = false;

    if k > 2*window

      % Previous observation window
      mass_previous = mass_hat_log( ...
        k-2*window:k-window-1);

      % Most recent observation window
      mass_recent = mass_hat_log( ...
        k-window:k-1);

      % Ensure both windows contain loaded samples
      loaded_window = all(attached_log( ...
        k-2*window:k-1));

      % Calculate moving averages
      mean_previous = mean(mass_previous);
      mean_recent = mean(mass_recent);

      % Difference between consecutive averages
      mean_difference = abs( ...
        mean_recent-mean_previous);

      % Recent mass estimation variability
      mass_std = std(mass_recent);

      % Statistical stability criterion
      mass_stable = loaded_window ...
        && mean_difference <= P.mass_mean_tol ...
        && mass_std <= P.mass_std_tol;

    end


    %% 4. MISSION MANAGER

    recovering = strcmp(M.state,'RECOVERY_HOVER');
    retrying = any(strcmp(M.state,{'RETRY_ASCEND','RETRY_ALIGN'}));
    state_before = M.state;
    if retrying
        % Quintic rest-to-rest reference, followed by measured settling.
        [pos_ref,vel_ref,acc_ref] = retry_reference( ...
            retry_start,retry_target,tk-retry_t0,retry_duration);
        pump_command = false; contact = false; supported = false;
        if tk-retry_t0 >= retry_duration && ...
                norm(X_body(1:3)-retry_target) <= 0.05 && ...
                norm(X_body(7:9)) <= 0.05 && ...
                norm(X_body(4:5)) <= 5*pi/180 && ...
                G.pressure <= 1000 && ~G.attached
            retry_settle = retry_settle + dt;
        else
            retry_settle = 0;
        end
        if G.attached || failed
            M.state = 'ABORT'; M.reason = 'Unsafe retry condition';
        elseif retry_settle >= 0.5
            if strcmp(M.state,'RETRY_ASCEND')
                M.state = 'RETRY_ALIGN';
                retry_start = X_body(1:3);
                retry_target = descent_template.start(:);
                retry_t0 = tk; retry_settle = 0;
                fprintf('t = %.2f s: RETRY_ALIGN\n',tk);
            else
                % Re-enter the original descent state with its original
                % target/duration, resetting state-local timing and settling.
                M = descent_template;
                M.start = X_body(1:3); M.t_enter = tk;
                M.settle = 0; M.reason = '';
                attempt_count = attempt_count + 1;
                attempt_times(end+1) = tk;
                fprintf('t = %.2f s: DESCEND_PICKUP attempt %d\n',tk,attempt_count);
            end
        elseif tk-retry_t0 >= 15
            M.state = 'ABORT'; M.reason = 'Retry motion timeout';
        end
    elseif recovering
        pos_ref = recovery_target; vel_ref = zeros(3,1);
        acc_ref = zeros(3,1); pump_command = false;
        contact = false; supported = false;
    else
        [M,pos_ref,vel_ref,acc_ref,pump_command] = ...
            mission_manager(M,X_body,G,contact,supported, ...
            mass_stable,failed,tk,P);
    end

    % Capture the mission manager's original descent configuration.
    if ~retrying && ~recovering && strcmp(M.state,'DESCEND_PICKUP') && ...
            ~strcmp(state_before,'DESCEND_PICKUP') && isempty(descent_template)
        descent_template = M;
        attempt_count = 1; attempt_times(end+1) = tk;
    end

    blocked_pump = pump_fault && ~G.attached && ...
        (strcmp(M.state,'GRIP') || strcmp(state_before,'GRIP'));
    if blocked_pump
        if isnan(fault_time), fault_time = tk; end
        pump_command = false;
    end
    retry_fault_active(k) = blocked_contact || blocked_pump;

    % Detect a lost payload during carrying states
    must_carry = any(strcmp(M.state,{
        'LIFT',
        'ESTIMATE',
        'TRANSPORT',
        'DESCEND_DELIVERY'
    }));

    if must_carry && ~G.attached

        M.state = 'ABORT';
        M.reason = 'Payload attachment lost';

    end

    %% 5. VACUUM GRIPPER UPDATE

    was_attached = G.attached;

    [G,F_vac,F_required,margin,failed] = ...
        vacuum_gripper( ...
            G,pump_command,contact,supported, ...
            payload_true,acc_prev,eta,dt,P);

    %% 6. HANDLE PAYLOAD TRANSITIONS

    if ~was_attached && G.attached

        attachment_time = tk;
        fprintf('t = %6.2f s: PAYLOAD ATTACHED\n',tk);

        % Loaded physical properties
        [m_true,J_true,cog_shift] = ...
            payload_model(payload_true,true,P);

        % Preserve body-origin continuity
        X = body_to_cog_state(X_body,cog_shift);

    elseif was_attached && ~G.attached

        % Recover body state using the loaded CoG
        X_body = cog_to_body_state(X,cog_shift);

        % Record actual payload position at detachment
        R_release = rotation_matrix( ...
            X_body(4),X_body(5),X_body(6));

        object_center = X_body(1:3) ...
            + R_release*[0;0;-P.payload_distance];

        if ~failed && delivery_contact ...
                && strcmp(M.state,'RELEASE')

            delivered = true;
            release_time = tk;
            fprintf('t = %6.2f s: PAYLOAD RELEASED\n',tk);

        else

            failed = true;
            loss_occurred = true;
            M.state = 'ABORT';
            M.reason = 'Unexpected detachment';

        end

        % Restore unloaded physical properties
        [m_true,J_true,cog_shift] = ...
            payload_model(payload_true,false,P);

        % Preserve body-origin continuity
        X = body_to_cog_state(X_body,cog_shift);

    end

    %% 7. UPDATE BODY-ORIGIN STATE

    X_body = cog_to_body_state(X,cog_shift);

    eta = X_body(4:6);

    R = rotation_matrix(eta(1),eta(2),eta(3));

    %% 8. ADAPTIVE INERTIA ESTIMATION

    J_hat = inertia_estimator(m_hat,P);

    %% 9. SELECT FLIGHT CONTROLLER
    yaw_ref = 0;
    m_control = m_hat;
    J_control = J_hat;
    if mode == 1
        m_control = m_nominal;
        J_control = J_nominal;
    end
    control_mass_log(k) = m_control;
    thrust_saturated = false;
    if use_dob
        dob_used_log(:,k) = F_hat;
        [T_des,eta_ref,D_dob] = position_controller_dob( ...
            X_body,pos_ref,vel_ref,acc_ref,yaw_ref,m_control,F_hat,P);
        dob_compensation_log(:,k) = D_dob.compensation;
    elseif use_pid
        if mode == 4
            [T_des,eta_ref,I_pos,D_pid] = position_controller_pid( ...
                X_body,pos_ref,vel_ref,acc_ref,yaw_ref,m_control, ...
                I_pos,motor_saturated_prev,P);
        else
            [T_des,eta_ref,I_pos,D_pid] = position_controller_xyz_pid( ...
                X_body,pos_ref,vel_ref,acc_ref,yaw_ref,m_control, ...
                I_pos,motor_saturated_prev,P);
        end
        integral_acc_log(:,k) = P.Ki_pos(:).*I_pos;
        thrust_saturated = D_pid.thrust_saturated;
    else
        [T_des,eta_ref] = position_controller( ...
            X_body,pos_ref,vel_ref,acc_ref,yaw_ref,m_control,P);
    end
    %% 10. ATTITUDE CONTROL
    tau_des = attitude_controller( ...
        X(4:6),X(10:12),eta_ref,J_control,P);

    %% 11. MOTOR ALLOCATION

    [omega_motors,saturated] = ...
        motor_allocation(T_des,tau_des,P);
    motor_saturated_prev = any(saturated(:)) || thrust_saturated;

    [T_actual,tau_actual] = ...
        motor_model(omega_motors,P);

    %% 12. NONLINEAR QUADCOPTER DYNAMICS

    % External wind disturbance
    F_ext = wind_disturbance(tk, wind_amplitude);

    % Store applied disturbance
    wind_log(:,k) = F_ext;

    % Actual physical dynamics
    X_dot = quadcopter_dynamics( ...
      X,T_actual,tau_actual, ...
      m_true,J_true,F_ext,tau_ext,P);

    %% 12.1 DISTURBANCE OBSERVER UPDATE
    % Simulated world-frame CoG acceleration measurement.
    if use_dob
    acceleration_measured = X_dot(7:9);
    acceleration_measured(1:2) = acceleration_measured(1:2) + noise_xy(:,k);
    acceleration_measured(3) = acceleration_measured(3) + noise(k);
    [F_hat, F_raw] = disturbance_observer( ...
        F_hat, acceleration_measured, X(4:6), ...
        T_actual, m_hat, dt, P);
    dob_estimate_log(:,k) = F_hat;
    dob_raw_log(:,k) = F_raw;
    end

    %% 13. PAYLOAD POSITION

    if G.attached

        % Position relative to drone body origin
        r_payload = [0;0;-P.payload_distance];

        object_center = X_body(1:3) ...
                        + R*r_payload;

    end

    %% 14. SUPERVISORY SAFETY CHECKS

    % Conservative design-load estimate using
    % maximum configured payload mass

    F_design_body = R' * ...
        (P.payload_max * ...
        (X_dot(7:9)+[0;0;P.g]));

    F_design = P.safety_factor * ...
        (max(0,F_design_body(3)) ...
        + norm(F_design_body(1:2)) ...
          / P.gripper_friction);

    if G.attached && ~supported ...
            && F_vac < F_design

        M.state = 'ABORT';
        M.reason = 'Insufficient holding-force reserve';

    end

    if failed && ~strcmp(M.state,'ABORT') && ~recovering
        M.state = 'ABORT';
        M.reason = 'Vacuum holding failure';
    end

    % Ground-level violation check
    if X_body(3) <= P.cup_offset

        M.state = 'ABORT';
        M.reason = 'Ground clearance violation';

    end

    % Recovery is only attempted unloaded, above the clearance threshold.
    % No landing/contact dynamics are assumed. The wind is NOT removed.
    % Retry only recognised pickup timeouts, never a flight/holding failure.
    eligible_timeout = any(strcmp(M.reason, ...
        {'Timeout in DESCEND_PICKUP','Attachment timeout'}));
    if strcmp(M.state,'ABORT') && ~recovering && ~retrying && ...
            eligible_timeout && ~G.attached && ~failed && ~loss_occurred && ...
            isnan(attachment_time) && ...
            X_body(3) > P.cup_offset + 0.10 && ~isempty(descent_template)
        retry_fail_times(end+1) = tk;
        retry_fail_reasons{end+1} = M.reason;
        fprintf('t = %.2f s: PICKUP TIMEOUT: %s\n',tk,M.reason);
        if isnan(detection_time)
            detection_time = tk; initial_reason = M.reason;
        end
        if retry_count < max_retries
            retry_count = retry_count + 1;
            retry_times(end+1) = tk;
            retry_start = X_body(1:3);
            retry_target = retry_start;
            retry_target(3) = max([retry_start(3),P.home(3),descent_template.start(3)]);
            retry_t0 = tk; retry_settle = 0;
            M.state = 'RETRY_ASCEND'; M.reason = '';
            fprintf('t = %.2f s: RETRY_ASCEND (%d/%d)\n',tk,retry_count,max_retries);
        end
    end
    if (fault_case ~= 0 || retry_count > 0) && strcmp(M.state,'ABORT') && ~recovering
        if isnan(detection_time), detection_time = tk; initial_reason = M.reason; end
        fprintf('t = %.2f s: FAULT DETECTED: %s\n',tk,M.reason);
        if ~G.attached && X_body(3) > P.cup_offset + 0.10
            recovery_target = X_body(1:3);
            recovery_target(3) = max(recovery_target(3),P.home(3));
            recovery_start = tk; stable_time = 0;
            M.state = 'RECOVERY_HOVER';
            recovery_status = 'IN_PROGRESS';
            failed = false;
        else
            recovery_status = 'UNRESOLVED_LOADED_OR_CLEARANCE';
        end
    elseif recovering
        if strcmp(M.state,'ABORT') || G.attached
            M.state = 'RECOVERY_FAILED'; recovery_status = 'FAILED';
        else
            stable = norm(X_body(1:3)-recovery_target) <= 0.05 ...
                && norm(X_body(7:9)) <= 0.05 ...
                && norm(X_body(4:5)) <= 5*pi/180 ...
                && ~any(saturated(:));
            if stable, stable_time = stable_time + dt;
            else, stable_time = 0; end
            if stable_time >= 1.0
                M.state = 'RECOVERED'; recovery_status = 'HOVER_VERIFIED';
            elseif tk-recovery_start >= 20
                M.state = 'RECOVERY_FAILED'; recovery_status = 'FAILED_TIMEOUT';
            end
        end
    end
    fault_log(k) = retry_fault_active(k);
    retry_log(k) = retry_count;
    attempt_log(k) = attempt_count;
    recovery_log(k) = recovering;

    %% 15. DATA LOGGING

    X_log(:,k) = X_body;

    pos_ref_log(:,k) = pos_ref;
    eta_ref_log(:,k) = eta_ref;

    mass_true_log(k) = m_true;
    mass_hat_log(k) = m_hat;

    inertia_true_log(:,k) = diag(J_true);
    inertia_hat_log(:,k) = diag(J_hat);

    pressure_log(k) = G.pressure;
    force_log(k) = F_vac;
    margin_log(k) = margin;

    attached_log(k) = G.attached;
    pump_log(k) = pump_command;

    contact_log(k) = contact;
    supported_log(k) = supported;

    motor_log(:,k) = omega_motors;
    thrust_log(k) = T_actual;

    sat_log(k) = any(saturated(:));
    failure_log(k) = failed || (loss_occurred && was_attached && ~G.attached);

    object_log(:,k) = object_center;
    state_log{k} = M.state;

    %% 16. MISSION TERMINATION

    if strcmp(M.state,'DONE')

        last_k = k;

        fprintf( ...
            't = %6.2f s: MISSION COMPLETED\n',tk);

        break;

    elseif any(strcmp(M.state,{'ABORT','RECOVERED','RECOVERY_FAILED'}))

        last_k = k;

        fprintf( ...
            't = %6.2f s: MISSION TERMINATED\n',tk);

        fprintf('Reason: %s\n',M.reason);

        break;

    end

    %% 17. ONLINE MASS ESTIMATION

    az_measured = X_dot(9) + noise(k);

    [m_hat,P_cov] = mass_estimator_rls( ...
        T_actual,az_measured, ...
        X(4),X(5),m_hat,P_cov,P);

    %% 18. NUMERICAL INTEGRATION

    acc_prev = X_dot(7:9);

    X = X + dt*X_dot;

end

%% TRIM SIMULATION DATA


idx = 1:last_k;

t = t(idx);

% Trim wind disturbance log
wind_log = wind_log(:,idx);

% Trim observer diagnostics using the same recorded indices.
dob_estimate_log = dob_estimate_log(:,idx);
dob_raw_log = dob_raw_log(:,idx);
dob_used_log = dob_used_log(:,idx);
dob_compensation_log = dob_compensation_log(:,idx);
assert(size(dob_estimate_log,2) == numel(t));
assert(size(dob_raw_log,2) == numel(t));
assert(size(dob_used_log,2) == numel(t));
assert(size(dob_compensation_log,2) == numel(t));

% Verify dimensions
assert(size(wind_log,2) == numel(t));

X_log = X_log(:,idx);

pos_ref_log = pos_ref_log(:,idx);
eta_ref_log = eta_ref_log(:,idx);

mass_true_log = mass_true_log(idx);
mass_hat_log = mass_hat_log(idx);

inertia_true_log = inertia_true_log(:,idx);
inertia_hat_log = inertia_hat_log(:,idx);

pressure_log = pressure_log(idx);
force_log = force_log(idx);
margin_log = margin_log(idx);

attached_log = attached_log(idx);
pump_log = pump_log(idx);

contact_log = contact_log(idx);
supported_log = supported_log(idx);

motor_log = motor_log(:,idx);
thrust_log = thrust_log(idx);

sat_log = sat_log(idx);
failure_log = failure_log(idx);

object_log = object_log(:,idx);
state_log = state_log(idx);

% Record a reason if the global simulation horizon is exhausted.
if ~any(strcmp(M.state,{'DONE','ABORT','RECOVERED','RECOVERY_FAILED'}))
    M.reason = ['Simulation time limit in ', M.state];
    if strcmp(recovery_status,'IN_PROGRESS'), recovery_status = 'FAILED_HORIZON'; end
    M.state = 'ABORT';
    state_log{end} = 'ABORT';
end

%% PERFORMANCE EVALUATION

position_error = pos_ref_log-X_log(1:3,:);

RMSE = sqrt(mean(position_error.^2,2));

RMSE_3D = sqrt(mean( ...
    sum(position_error.^2,1)));

mass_RMSE = sqrt(mean( ...
    (mass_true_log-mass_hat_log).^2));

final_position_error = ...
    norm(X_log(1:3,end)-P.home);

final_velocity = norm(X_log(7:9,end));

delivery_target = P.delivery_top ...
    - [0;0;P.object_height/2];

if delivered
    delivery_error = norm(object_log(:,end)-delivery_target);
else
    delivery_error = NaN;
end

flight_loaded = attached_log ...
                & ~supported_log;

attachment_events = sum( ...
    diff([0,attached_log]) == 1);

release_events = sum( ...
    diff([0,attached_log]) == -1);

mission_success = strcmp(M.state,'DONE') ...
                  && delivered ...
                  && ~G.attached ...
                  && sum(failure_log)==0;

%% NUMERICAL RESULTS

fprintf('\n--- EXPERIMENT 12.5.1 RESULTS ---\n');

fprintf('Final mission state: %s\n',M.state);

fprintf('Mission duration: %.4f s\n',t(end));

fprintf('Payload mass: %.4f kg\n',payload_true);

fprintf('Attachment time: %.4f s\n',attachment_time);

fprintf('Release time: %.4f s\n',release_time);

fprintf('Attachment events: %d\n',attachment_events);
fprintf('Release events: %d\n',release_events);

fprintf('\nFLIGHT PERFORMANCE\n');

fprintf('X RMSE: %.6f m\n',RMSE(1));
fprintf('Y RMSE: %.6f m\n',RMSE(2));
fprintf('Z RMSE: %.6f m\n',RMSE(3));

fprintf('3D RMSE: %.6f m\n',RMSE_3D);

fprintf('Final position error: %.6f m\n', ...
        final_position_error);

fprintf('Final velocity: %.6f m/s\n', ...
        final_velocity);

fprintf('Mass estimation RMSE: %.6f kg\n', ...
        mass_RMSE);

fprintf('\nGRIPPER PERFORMANCE\n');

fprintf('Maximum vacuum pressure: %.4f kPa\n', ...
        max(pressure_log)/1000);

fprintf('Maximum suction force: %.6f N\n', ...
        max(force_log));

if any(flight_loaded)

    fprintf('Minimum airborne holding margin: %.6f N\n', ...
            min(margin_log(flight_loaded)));

end

fprintf('Suction failures: %d\n',sum(failure_log));

fprintf('Delivery position error: %.6f m\n', ...
        delivery_error);

fprintf('Motor saturation samples: %d\n', ...
        sum(sat_log));

fprintf('Maximum motor speed: %.6f rad/s\n', ...
        max(motor_log(:)));

fprintf('Final estimated mass: %.6f kg\n', ...
        mass_hat_log(end));

fprintf('Final vacuum pressure: %.6f kPa\n', ...
        pressure_log(end)/1000);

fprintf('\n');

if mission_success

    fprintf('AUTONOMOUS MISSION: SUCCESS\n');

else

    fprintf('AUTONOMOUS MISSION: FAILED\n');
    fprintf('Reason: %s\n',M.reason);

end


%% RETURN EXPERIMENT RESULTS

results.payload = payload_true;

results.noise_std = noise_std;

results.seed = seed;

results.success = mission_success;

results.final_state = M.state;

results.abort_reason = M.reason;

results.duration = t(end);

results.RMSE_x = RMSE(1);
results.RMSE_y = RMSE(2);
results.RMSE_z = RMSE(3);

results.RMSE_3D = RMSE_3D;

results.mass_RMSE = mass_RMSE;

results.final_position_error = final_position_error;

results.final_velocity = final_velocity;

results.delivery_error = delivery_error;

results.attachment_time = attachment_time;

results.release_time = release_time;

results.attachment_events = attachment_events;

results.release_events = release_events;

results.suction_failures = sum(failure_log);

results.motor_saturation = sum(sat_log);

results.max_motor_speed = max(motor_log(:));

results.max_thrust = max(thrust_log);

results.max_pressure = max(pressure_log);

results.final_mass = mass_hat_log(end);

results.final_mass_error = ...
    abs(mass_true_log(end)-mass_hat_log(end));

if any(flight_loaded)

    results.min_holding_margin = ...
        min(margin_log(flight_loaded));

else

    results.min_holding_margin = NaN;

end

if any(attached_log)

    idx_loaded = logical(attached_log);

    results.loaded_mass_RMSE = sqrt(mean( ...
        (mass_true_log(idx_loaded) ...
        - mass_hat_log(idx_loaded)).^2));

else

    results.loaded_mass_RMSE = NaN;

end

% Independent performance criteria
results.performance_pass = ...
    mission_success ...
    && attachment_events == 1 ...
    && release_events == 1 ...
    && final_position_error < 0.05 ...
    && final_velocity < 0.05 ...
    && delivery_error < 0.04 ...
    && results.min_holding_margin >= 0 ...
    && results.motor_saturation == 0;

% Preserve simulation data for future animation
results.t = t;
results.X = X_log;
results.reference = pos_ref_log;
results.object = object_log;
results.attached = attached_log;
results.pressure = pressure_log;
results.motor_speeds = motor_log;
results.thrust = thrust_log;
results.mass_true = mass_true_log;
results.mass_estimated = mass_hat_log;
results.states = state_log;

% Report validation consistently in both plotting and batch modes.
if results.performance_pass
    fprintf('\nAUTONOMOUS MISSION TESTS PASSED.\n');
else
    fprintf('\nAUTONOMOUS MISSION PERFORMANCE CRITERIA NOT MET.\n');
end


% Wind disturbance metrics
results.wind_amplitude = wind_amplitude;

results.wind_force = wind_log;

results.max_wind_force = max( ...
    sqrt(sum(wind_log.^2,1)));

results.RMS_wind_force = sqrt(mean( ...
    sum(wind_log.^2,1)));

fprintf('\nWIND DISTURBANCE PERFORMANCE\n');

fprintf('Wind amplitude limit: %.4f N\n', ...
        wind_amplitude);

fprintf('Maximum applied wind force: %.6f N\n', ...
        results.max_wind_force);

fprintf('RMS wind force: %.6f N\n', ...
        results.RMS_wind_force);

%% DISTURBANCE OBSERVER METRICS
results.controller = labels{mode};
results.mode = mode;
results.control_mass = control_mass_log(idx);
results.integral_acceleration = integral_acc_log(:,idx);
results.contact = contact_log;
results.supported = supported_log;
results.fault_case = fault_case;
results.fault_time = fault_time;
results.detection_time = detection_time;
results.detection_delay = detection_time - fault_time;
results.initial_failure_reason = initial_reason;
results.recovery_status = recovery_status;
results.recovery_duration = t(end)-recovery_start;
results.recovery_target = recovery_target;
results.recovery_error = NaN;
if isfinite(recovery_start)
    results.recovery_error = norm(X_log(1:3,end)-recovery_target);
end
results.payload_loss = loss_occurred;
results.retry_count = retry_count;
results.attempt_count = attempt_count;
results.max_retries = max_retries;
results.retry_times = retry_times;
results.attempt_times = attempt_times;
results.retry_failure_times = retry_fail_times;
results.retry_failure_reasons = retry_fail_reasons;
results.retry_history = retry_log(idx);
results.attempt_history = attempt_log(idx);
results.retry_fault_active = retry_fault_active(idx);
fprintf('\n--- BOUNDED RETRY PERFORMANCE ---\n');
fprintf('Pickup attempts: %d\n',attempt_count);
fprintf('Retries initiated: %d / %d\n',retry_count,max_retries);
fprintf('Pickup timeouts: %d\n',numel(retry_fail_times));
results.fault_active = fault_log(idx);
results.recovery_active = recovery_log(idx);
results.holding_margin = margin_log;
results.pump = pump_log;
results.ground_violation = any(X_log(3,:) <= P.cup_offset);
results.recovery_verified = strcmp(recovery_status,'HOVER_VERIFIED') ...
    && ~results.ground_violation;
fprintf('\n--- FAILURE HANDLING ---\n');
fprintf('Injected fault time: %.3f s\n',fault_time);
fprintf('Detection time: %.3f s\n',detection_time);
fprintf('Initial failure: %s\n',initial_reason);
fprintf('Final failure: %s\n',M.reason);
fprintf('Recovery status: %s\n',recovery_status);
fprintf('Recovery verified: %d\n',results.recovery_verified);
fprintf('Payload loss: %d\n',loss_occurred);
results.performance_pass = results.performance_pass && results.suction_failures == 0;
fprintf('Controller: %s\n',results.controller);
if use_dob
results.wind_estimated = dob_estimate_log;
results.wind_raw = dob_raw_log;
results.wind_estimate_used = dob_used_log;
results.dob_compensation = dob_compensation_log;
wind_error = wind_log - dob_estimate_log;
results.wind_RMSE_x = sqrt(mean(wind_error(1,:).^2));
results.wind_RMSE_y = sqrt(mean(wind_error(2,:).^2));
results.wind_RMSE = sqrt(mean(sum(wind_error.^2,1)));
results.max_estimated_wind = max(sqrt(sum(dob_estimate_log.^2,1)));
results.max_dob_compensation = max(sqrt(sum(dob_compensation_log.^2,1)));
results.wind_control_RMSE = sqrt(mean(sum((wind_log-dob_used_log).^2,1)));
fprintf('\nDISTURBANCE OBSERVER PERFORMANCE\n');
fprintf('Wind X RMSE: %.6f N\n', results.wind_RMSE_x);
fprintf('Wind Y RMSE: %.6f N\n', results.wind_RMSE_y);
fprintf('Overall wind estimation RMSE: %.6f N\n', results.wind_RMSE);
fprintf('Control-time wind RMSE: %.6f N\n', results.wind_control_RMSE);
fprintf('Maximum estimated disturbance: %.6f N\n', results.max_estimated_wind);
fprintf('Maximum compensation: %.6f m/s^2\n', results.max_dob_compensation);

else
    results.wind_RMSE = NaN;
    results.wind_control_RMSE = NaN;
end

% Skip figures during batch experiments
if ~show_plots

    return;

end


%% FIGURE 1: COMPLETE 3D MISSION

figure;

plot3(X_log(1,:),X_log(2,:),X_log(3,:), ...
      'b','LineWidth',2);

hold on;

plot3(pos_ref_log(1,:), ...
      pos_ref_log(2,:), ...
      pos_ref_log(3,:), ...
      'k--','LineWidth',1.2);

plot3(object_log(1,:), ...
      object_log(2,:), ...
      object_log(3,:), ...
      'r','LineWidth',2);

plot3(P.home(1),P.home(2),P.home(3), ...
      'go','MarkerSize',9,'LineWidth',2);

xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');

title('ANKA V3 - Autonomous Pick and Place');

legend('Drone','Reference','Payload','Home');

grid on;
view(3);

%% FIGURE 2: POSITION TRACKING

figure;

names = {'X','Y','Z'};

for i = 1:3

    subplot(3,1,i);

    plot(t,pos_ref_log(i,:), ...
         'k--','LineWidth',1.3);

    hold on;

    plot(t,X_log(i,:), ...
         'b','LineWidth',1.5);

    ylabel([names{i},' (m)']);

    legend('Reference','Actual');

    grid on;

end

xlabel('Time (s)');

%% FIGURE 3: MASS AND INERTIA

figure;

subplot(3,1,1);

plot(t,mass_true_log,'b','LineWidth',2);
hold on;
plot(t,mass_hat_log,'r--','LineWidth',1.5);

ylabel('Mass (kg)');
legend('Actual','Estimated');
title('Adaptive Parameter Estimation');
grid on;

subplot(3,1,2);

plot(t,inertia_true_log(1,:),'b','LineWidth',2);
hold on;
plot(t,inertia_hat_log(1,:),'r--','LineWidth',1.5);

ylabel('Ix (kg*m^2)');
legend('Actual','Estimated');
grid on;

subplot(3,1,3);

plot(t,inertia_true_log(2,:),'b','LineWidth',2);
hold on;
plot(t,inertia_hat_log(2,:),'r--','LineWidth',1.5);

ylabel('Iy (kg*m^2)');
xlabel('Time (s)');
legend('Actual','Estimated');
grid on;

%% FIGURE 4: GRIPPER PHYSICS

figure;

subplot(4,1,1);

plot(t,pressure_log/1000, ...
     'b','LineWidth',1.5);

ylabel('Pressure (kPa)');
title('Autonomous Vacuum Gripper');
grid on;

subplot(4,1,2);

plot(t,force_log,'b','LineWidth',1.5);

ylabel('Suction (N)');
grid on;

subplot(4,1,3);

plot(t,margin_log,'b','LineWidth',1.5);
hold on;
plot(t,zeros(size(t)),'k--');

ylabel('Margin (N)');
grid on;

subplot(4,1,4);

stairs(t,attached_log,'g','LineWidth',1.5);
hold on;
stairs(t,pump_log,'b--','LineWidth',1.2);

ylabel('State');
xlabel('Time (s)');
legend('Attached','Pump');

ylim([-0.1,1.1]);
grid on;

%% FIGURE 5: MISSION STATES

figure;

states = {
    'HOVER',
    'APPROACH',
    'DESCEND_PICKUP',
    'GRIP',
    'LIFT',
    'ESTIMATE',
    'TRANSPORT',
    'DESCEND_DELIVERY',
    'RELEASE',
    'ASCEND',
    'RETURN',
    'FINAL_HOVER',
    'DONE',
    'ABORT',
    'RECOVERY_HOVER',
    'RECOVERED',
    'RECOVERY_FAILED',
    'RETRY_ASCEND',
    'RETRY_ALIGN'
};

state_id = zeros(size(t));

for k = 1:length(t)

    state_id(k) = find(strcmp( ...
        states,state_log{k}),1);

end

stairs(t,state_id,'b','LineWidth',2);

set(gca,'YTick',1:length(states));
set(gca,'YTickLabel',states);

ylim([0.5,length(states)+0.5]);

xlabel('Time (s)');
ylabel('Mission state');

title('Feedback-Driven Mission State Machine');

grid on;

%% FIGURE 6: MOTOR PERFORMANCE

figure;

subplot(2,1,1);

plot(t,motor_log','LineWidth',1.3);

ylabel('Motor speed (rad/s)');
legend('M1','M2','M3','M4');
grid on;

subplot(2,1,2);

plot(t,thrust_log,'LineWidth',1.5);

ylabel('Thrust (N)');
xlabel('Time (s)');
grid on;

%% FIGURE 7: WIND DISTURBANCE RESPONSE

figure;

subplot(3,1,1);

plot(t,wind_log','LineWidth',1.5);

ylabel('Force (N)');

legend('Fx','Fy','Fz');

title('ANKA V3 - External Wind Disturbance');

grid on;

subplot(3,1,2);

wind_magnitude = sqrt(sum(wind_log.^2,1));

plot(t,wind_magnitude,'b','LineWidth',1.5);

ylabel('Force magnitude (N)');

grid on;

subplot(3,1,3);

position_error_norm = sqrt(sum( ...
    (pos_ref_log-X_log(1:3,:)).^2,1));

plot(t,position_error_norm, ...
     'r','LineWidth',1.5);

ylabel('3D tracking error (m)');
xlabel('Time (s)');

grid on;

%% FIGURE 8: CONTROLLER DIAGNOSTICS
if use_dob
figure;
subplot(4,1,1);
plot(t,wind_log(1,:),'k--','LineWidth',1.5); hold on;
plot(t,dob_estimate_log(1,:),'b','LineWidth',1.5);
ylabel('Fx (N)'); legend('Actual','Estimated');
title('ANKA V3 - Disturbance Observer'); grid on;
subplot(4,1,2);
plot(t,wind_log(2,:),'k--','LineWidth',1.5); hold on;
plot(t,dob_estimate_log(2,:),'b','LineWidth',1.5);
ylabel('Fy (N)'); legend('Actual','Estimated'); grid on;
subplot(4,1,3);
plot(t,sqrt(sum(wind_error.^2,1)),'r','LineWidth',1.5);
ylabel('Force error (N)'); grid on;
subplot(4,1,4);
plot(t,dob_compensation_log(1,:),'b','LineWidth',1.5); hold on;
plot(t,dob_compensation_log(2,:),'r','LineWidth',1.5);
ylabel('Compensation (m/s^2)'); xlabel('Time (s)');
legend('X compensation','Y compensation'); grid on;
elseif use_pid
    figure;
    subplot(2,1,1); plot(t,results.integral_acceleration'); grid on;
    ylabel('Integral acceleration (m/s^2)'); legend('X','Y','Z');
    title(labels{mode});
    subplot(2,1,2); plot(t,mass_true_log,'k--',t,results.control_mass,'b');
    grid on; ylabel('Mass (kg)'); xlabel('Time (s)');
    legend('True mass','Controller mass');
end
figure;
subplot(3,1,1); stairs(t,results.attempt_history,'b','LineWidth',1.5);
ylabel('Attempt'); ylim([-0.1 3.3]); grid on;
title('ANKA V3 - Bounded pickup retries');
subplot(3,1,2);
stairs(t,double(results.retry_fault_active),'r','LineWidth',1.5);
ylabel('Fault active'); ylim([-0.1 1.2]); grid on;
subplot(3,1,3); stairs(t,results.retry_history,'b','LineWidth',1.5);
ylabel('Retries'); xlabel('Time (s)'); ylim([-0.1 2.3]); grid on;
end % run_mission_retries

function [p,v,a] = retry_reference(p0,p1,elapsed,T)
    u = min(1,max(0,elapsed/T));
    d = p1-p0;
    p = p0 + d*(10*u^3-15*u^4+6*u^5);
    v = d*(30*u^2-60*u^3+30*u^4)/T;
    a = d*(60*u-180*u^2+120*u^3)/T^2;
end
