
clear;
clc;
close all;

addpath(genpath(pwd));

%% EXPERIMENT 12.3.4
% Tuned DOB Wind Robustness Validation

%% 1. EXPERIMENT PARAMETERS

payload = 0.4;
noise_std = 0.05;

wind_levels = [0, 0.25, 0.50, 1.00, 1.50, 2.00];

seeds = 1:5;

% Optimised controller parameters
dob_tau = 0.04;
kp_scale = 1.5;
kd_scale = 1.5;

N = length(wind_levels);
S = length(seeds);

%% 2. DATA STORAGE

success = zeros(N,S);
performance_pass = zeros(N,S);

duration = NaN(N,S);

RMSE_3D = NaN(N,S);
RMSE_x = NaN(N,S);
RMSE_y = NaN(N,S);
RMSE_z = NaN(N,S);

mass_RMSE = NaN(N,S);

% Metrics including aborted missions
attempt_RMSE = NaN(N,S);
attempt_duration = NaN(N,S);

final_error = NaN(N,S);
final_velocity = NaN(N,S);
delivery_error = NaN(N,S);

holding_margin = NaN(N,S);

max_motor = NaN(N,S);
max_thrust = NaN(N,S);

peak_wind = NaN(N,S);
wind_RMSE = NaN(N,S);
wind_control_RMSE = NaN(N,S);

max_compensation = NaN(N,S);

failures = zeros(N,S);
saturation = zeros(N,S);

all_results = cell(N,S);
abort_reasons = cell(N,S);

%% 3. EXECUTE AUTONOMOUS MISSIONS

for i = 1:N

    for j = 1:S

        fprintf('\n====================================\n');

        fprintf('EXPERIMENT 12.3.4\n');

        fprintf('Wind amplitude: %.2f N\n', ...
                wind_levels(i));

        fprintf('Random seed: %d\n', seeds(j));

        fprintf('Mission: %d / %d\n', ...
                (i-1)*S+j, N*S);

        fprintf('====================================\n');

        R = run_autonomous_mission_v5_1( ...
            payload, ...
            noise_std, ...
            seeds(j), ...
            false, ...
            wind_levels(i), ...
            dob_tau, ...
            kp_scale, ...
            kd_scale);

        all_results{i,j} = R;

        %% Mission outcome

        success(i,j) = R.success;

        performance_pass(i,j) = ...
            R.performance_pass;

        failures(i,j) = ...
            R.suction_failures;

        saturation(i,j) = ...
            R.motor_saturation;

        %% Metrics for all attempted missions

        attempt_RMSE(i,j) = R.RMSE_3D;

        attempt_duration(i,j) = R.duration;

        max_motor(i,j) = ...
            R.max_motor_speed;

        max_thrust(i,j) = ...
            R.max_thrust;

        peak_wind(i,j) = ...
            R.max_wind_force;

        wind_RMSE(i,j) = ...
            R.wind_RMSE;

        wind_control_RMSE(i,j) = ...
            R.wind_control_RMSE;

        max_compensation(i,j) = ...
            R.max_dob_compensation;

        % Holding margin is meaningful only if
        % a payload was carried.

        if isfield(R,'min_holding_margin')

            margin = R.min_holding_margin;

            if isscalar(margin) && isfinite(margin)

                holding_margin(i,j) = margin;

            end

        end

        %% Completed mission metrics

        if R.success

            duration(i,j) = R.duration;

            RMSE_3D(i,j) = R.RMSE_3D;
            RMSE_z(i,j) = R.RMSE_z;

            if isfield(R,'RMSE_x')
                RMSE_x(i,j) = R.RMSE_x;
            end

            if isfield(R,'RMSE_y')
                RMSE_y(i,j) = R.RMSE_y;
            end

            mass_RMSE(i,j) = R.mass_RMSE;

            final_error(i,j) = ...
                R.final_position_error;

            delivery_error(i,j) = ...
                R.delivery_error;

            if isfield(R,'final_velocity')
                final_velocity(i,j) = ...
                    R.final_velocity;
            end

            abort_reasons{i,j} = '';

        else

            abort_reasons{i,j} = R.abort_reason;

        end

    end

end

%% 4. STATISTICAL EVALUATION

success_rate = 100*mean(success,2);

pass_rate = 100*mean(performance_pass,2);

mean_3D = NaN(N,1);
std_3D = NaN(N,1);

mean_z = NaN(N,1);
std_z = NaN(N,1);

mean_mass = NaN(N,1);

mean_duration = NaN(N,1);

mean_final = NaN(N,1);
mean_delivery = NaN(N,1);

mean_wind_RMSE = NaN(N,1);
std_wind_RMSE = NaN(N,1);

mean_control_RMSE = NaN(N,1);

min_margin = NaN(N,1);

peak_motor = NaN(N,1);
peak_thrust = NaN(N,1);
max_wind = NaN(N,1);

peak_compensation = NaN(N,1);

mean_attempt_RMSE = NaN(N,1);

for i = 1:N

    valid = logical(success(i,:));

    %% Statistics for completed missions

    if any(valid)

        mean_3D(i) = ...
            mean(RMSE_3D(i,valid));

        std_3D(i) = ...
            std(RMSE_3D(i,valid));

        mean_z(i) = ...
            mean(RMSE_z(i,valid));

        std_z(i) = ...
            std(RMSE_z(i,valid));

        mean_mass(i) = ...
            mean(mass_RMSE(i,valid));

        mean_duration(i) = ...
            mean(duration(i,valid));

        mean_final(i) = ...
            mean(final_error(i,valid));

        mean_delivery(i) = ...
            mean(delivery_error(i,valid));

    end

    %% Holding margin

    valid_margin = isfinite(holding_margin(i,:));

    if any(valid_margin)

        min_margin(i) = ...
            min(holding_margin(i,valid_margin));

    end

    %% Statistics for all attempted missions

    mean_wind_RMSE(i) = ...
        mean(wind_RMSE(i,:));

    std_wind_RMSE(i) = ...
        std(wind_RMSE(i,:));

    mean_control_RMSE(i) = ...
        mean(wind_control_RMSE(i,:));

    peak_motor(i) = max(max_motor(i,:));

    peak_thrust(i) = max(max_thrust(i,:));

    max_wind(i) = max(peak_wind(i,:));

    peak_compensation(i) = ...
        max(max_compensation(i,:));

    mean_attempt_RMSE(i) = ...
        mean(attempt_RMSE(i,:));

end

%% 5. NUMERICAL SUMMARY

fprintf('\n--- EXPERIMENT 12.3.4 SUMMARY ---\n\n');

fprintf(['Wind    Success    Pass     ', ...
         '3D RMSE   Z RMSE   Mass RMSE\n']);

for i = 1:N

    fprintf(['%.2f N   %6.1f%%   %6.1f%%   ', ...
             '%.5f   %.5f   %.5f\n'], ...
             wind_levels(i), ...
             success_rate(i), ...
             pass_rate(i), ...
             mean_3D(i), ...
             mean_z(i), ...
             mean_mass(i));

end

fprintf('\n--- DISTURBANCE OBSERVER METRICS ---\n\n');

fprintf(['Wind    Force RMSE   Control RMSE   ', ...
         'Peak compensation\n']);

for i = 1:N

    fprintf('%.2f N    %.6f     %.6f       %.6f\n', ...
            wind_levels(i), ...
            mean_wind_RMSE(i), ...
            mean_control_RMSE(i), ...
            peak_compensation(i));

end

fprintf('\n--- MISSION SAFETY METRICS ---\n\n');

fprintf(['Wind    Min margin   Peak motor   ', ...
         'Duration\n']);

for i = 1:N

    fprintf('%.2f N    %.6f     %.3f     %.3f\n', ...
            wind_levels(i), ...
            min_margin(i), ...
            peak_motor(i), ...
            mean_duration(i));

end

fprintf('\nTotal missions: %d\n', N*S);

fprintf('Successful missions: %d/%d\n', ...
        sum(success(:)), N*S);

fprintf('Overall success rate: %.2f %%\n', ...
        100*mean(success(:)));

fprintf('Overall performance pass rate: %.2f %%\n', ...
        100*mean(performance_pass(:)));

fprintf('Total suction failures: %d\n', ...
        sum(failures(:)));

fprintf('Total motor saturation samples: %d\n', ...
        sum(saturation(:)));

%% 6. FAILED MISSIONS

fprintf('\n--- FAILED MISSIONS ---\n');

for i = 1:N

    for j = 1:S

        if ~success(i,j)

            fprintf('Wind %.2f N | Seed %d | %s\n', ...
                    wind_levels(i), ...
                    seeds(j), ...
                    abort_reasons{i,j});

        end

    end

end

%% 7. SAVE RESULTS

if ~exist('results','dir')
    mkdir('results');
end

summary = [ ...
    wind_levels(:), ...
    success_rate, ...
    pass_rate, ...
    mean_3D, ...
    std_3D, ...
    mean_z, ...
    std_z, ...
    mean_mass, ...
    mean_duration, ...
    mean_final, ...
    mean_delivery, ...
    min_margin, ...
    peak_motor, ...
    peak_thrust, ...
    max_wind, ...
    mean_wind_RMSE, ...
    std_wind_RMSE, ...
    mean_control_RMSE, ...
    peak_compensation, ...
    mean_attempt_RMSE];

save('results/experiment_12_3_4.mat', ...
     'summary', ...
     'all_results', ...
     'wind_levels', ...
     'seeds', ...
     'payload', ...
     'noise_std', ...
     'dob_tau', ...
     'kp_scale', ...
     'kd_scale', ...
     'success', ...
     'performance_pass', ...
     'RMSE_3D', ...
     'RMSE_x', ...
     'RMSE_y', ...
     'RMSE_z', ...
     'mass_RMSE', ...
     'attempt_RMSE', ...
     'attempt_duration', ...
     'duration', ...
     'final_error', ...
     'final_velocity', ...
     'delivery_error', ...
     'wind_RMSE', ...
     'wind_control_RMSE', ...
     'holding_margin', ...
     'max_motor', ...
     'max_thrust', ...
     'peak_wind', ...
     'max_compensation', ...
     'failures', ...
     'saturation', ...
     'abort_reasons');

fid = fopen('results/experiment_12_3_4.csv','w');

assert(fid >= 0);

fprintf(fid, ...
    ['Wind_amplitude,Success_rate,Pass_rate,', ...
     'Mean_3D_RMSE,Std_3D_RMSE,', ...
     'Mean_Z_RMSE,Std_Z_RMSE,', ...
     'Mass_RMSE,Duration,Final_error,', ...
     'Delivery_error,Min_margin,', ...
     'Peak_motor,Peak_thrust,Peak_wind,', ...
     'Wind_RMSE,Std_wind_RMSE,', ...
     'Control_wind_RMSE,Peak_compensation,', ...
     'Mean_attempt_RMSE\n']);

fclose(fid);

dlmwrite('results/experiment_12_3_4.csv', ...
         summary, ...
         '-append', ...
         'delimiter',',', ...
         'precision','%.8f');

%% 8. FIGURE 1: TRACKING PERFORMANCE

figure;

subplot(3,1,1);

h = errorbar(wind_levels(:), ...
             mean_3D, std_3D, 'bo-');

set(h,'linewidth',1.5);

ylabel('3D RMSE (m)');

title('ANKA - Tuned DOB Wind Robustness');

grid on;

subplot(3,1,2);

h = errorbar(wind_levels(:), ...
             mean_z, std_z, 'ro-');

set(h,'linewidth',1.5);

ylabel('Altitude RMSE (m)');

grid on;

subplot(3,1,3);

plot(wind_levels,mean_mass, ...
     'ko-','LineWidth',1.5);

ylabel('Mass RMSE (kg)');

xlabel('Wind amplitude limit (N)');

grid on;

%% 9. FIGURE 2: MISSION PERFORMANCE

figure;

subplot(2,1,1);

plot(wind_levels,success_rate, ...
     'bo-','LineWidth',1.5);

hold on;

plot(wind_levels,pass_rate, ...
     'rs--','LineWidth',1.5);

ylabel('Success rate (%)');

legend('Mission success','Performance pass');

ylim([0,105]);

grid on;

subplot(2,1,2);

plot(wind_levels,mean_duration, ...
     'bo-','LineWidth',1.5);

ylabel('Completed mission duration (s)');

xlabel('Wind amplitude limit (N)');

grid on;

%% 10. FIGURE 3: GRIPPER AND ACTUATOR SAFETY

P = parameters();

figure;

subplot(3,1,1);

plot(wind_levels,min_margin, ...
     'bo-','LineWidth',1.5);

hold on;

plot(wind_levels,zeros(1,N),'r--');

ylabel('Holding margin (N)');

legend('Minimum airborne margin','Design limit');

grid on;

subplot(3,1,2);

plot(wind_levels,peak_thrust, ...
     'bo-','LineWidth',1.5);

hold on;

plot(wind_levels,P.Tmax*ones(1,N),'r--');

ylabel('Maximum thrust (N)');

legend('Actual','Limit');

grid on;

subplot(3,1,3);

plot(wind_levels,peak_motor, ...
     'bo-','LineWidth',1.5);

hold on;

plot(wind_levels, ...
     P.omega_max*ones(1,N),'r--');

ylabel('Motor speed (rad/s)');

xlabel('Wind amplitude limit (N)');

legend('Actual','Limit');

grid on;

%% 11. FIGURE 4: POSITION ACCURACY

figure;

plot(wind_levels,mean_final, ...
     'bo-','LineWidth',1.5);

hold on;

plot(wind_levels,mean_delivery, ...
     'rs-','LineWidth',1.5);

plot(wind_levels,0.05*ones(1,N),'b--');

plot(wind_levels,0.04*ones(1,N),'r--');

xlabel('Wind amplitude limit (N)');

ylabel('Position error (m)');

title('Completed Mission Position and Release Accuracy');

legend('Final position error', ...
       'Release position error', ...
       'Final position tolerance', ...
       'Release tolerance');

grid on;

%% 12. FIGURE 5: DISTURBANCE OBSERVER

figure;

subplot(3,1,1);

h = errorbar(wind_levels(:), ...
             mean_wind_RMSE, ...
             std_wind_RMSE,'bo-');

set(h,'linewidth',1.5);

ylabel('Force RMSE (N)');

title('Tuned Disturbance Observer Performance');

grid on;

subplot(3,1,2);

plot(wind_levels,mean_control_RMSE, ...
     'ro-','LineWidth',1.5);

ylabel('Control-time RMSE (N)');

grid on;

subplot(3,1,3);

plot(wind_levels,peak_compensation, ...
     'ko-','LineWidth',1.5);

ylabel('Compensation (m/s^2)');

xlabel('Wind amplitude limit (N)');

grid on;

%% 13. FIGURE 6: COMPARISON WITH ORIGINAL PD

% Previously measured Experiment 12.3 results
original_PD_success = [100,0,0,0,0,0];

figure;

bar(wind_levels(:), ...
    [original_PD_success(:),success_rate]);

xlabel('Wind amplitude limit (N)');

ylabel('Mission success rate (%)');

title('Adaptive PD versus Tuned DOB');

legend('Original adaptive PD', ...
       'Tuned adaptive PD + DOB');

ylim([0,105]);

grid on;

%% 14. FIGURE 7: ALL ATTEMPTED MISSIONS

figure;

plot(wind_levels,mean_attempt_RMSE, ...
     'ko-','LineWidth',1.5);

hold on;

plot(wind_levels,mean_3D, ...
     'bo--','LineWidth',1.5);

xlabel('Wind amplitude limit (N)');

ylabel('3D RMSE (m)');

title('Attempted versus Completed Missions');

legend('All attempted missions', ...
       'Completed missions only');

grid on;

fprintf('\nTUNED DOB WIND ROBUSTNESS COMPLETED.\n');

fprintf('Results saved in results/ directory.\n');

