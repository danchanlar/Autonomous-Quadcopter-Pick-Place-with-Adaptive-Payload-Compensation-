
clear;
clc;
close all;

addpath('experiments');
addpath('models');
addpath('controllers');
addpath('estimation');
addpath('mission');

%% EXPERIMENT PARAMETERS

payload = 0.4;

noise_levels = [0, 0.05, 0.10, 0.20, 0.50, 1.00];

seeds = 1:5;

N = length(noise_levels);
S = length(seeds);

%% DATA STORAGE

success = zeros(N,S);
performance_pass = zeros(N,S);

duration = NaN(N,S);

RMSE_3D = NaN(N,S);
RMSE_z = NaN(N,S);
RMSE_mass = NaN(N,S);

final_error = NaN(N,S);
delivery_error = NaN(N,S);

holding_margin = NaN(N,S);

max_motor = NaN(N,S);
max_thrust = NaN(N,S);

steady_mass_error = NaN(N,S);

failures = zeros(N,S);
saturation = zeros(N,S);

all_results = cell(N,S);

%% EXECUTE ROBUSTNESS EXPERIMENTS

for i = 1:N

    for j = 1:S

        fprintf('\n=================================\n');

        fprintf('Noise level: %.2f m/s^2\n', ...
                noise_levels(i));

        fprintf('Trial: %d / %d\n',j,S);

        fprintf('=================================\n');

        % Execute autonomous mission
        R = run_autonomous_mission_v2( ...
            payload, ...
            noise_levels(i), ...
            seeds(j), ...
            false);

        all_results{i,j} = R;

        % Mission outcome
        success(i,j) = R.success;

        performance_pass(i,j) = ...
            R.performance_pass;

        failures(i,j) = R.suction_failures;

        saturation(i,j) = R.motor_saturation;

        % Retain performance metrics for
        % successfully completed missions
        if R.success

            duration(i,j) = R.duration;

            RMSE_3D(i,j) = R.RMSE_3D;

            RMSE_z(i,j) = R.RMSE_z;

            RMSE_mass(i,j) = R.mass_RMSE;

            final_error(i,j) = ...
                R.final_position_error;

            delivery_error(i,j) = ...
                R.delivery_error;

            holding_margin(i,j) = ...
                R.min_holding_margin;

            max_motor(i,j) = R.max_motor_speed;

            max_thrust(i,j) = R.max_thrust;

            % Steady-state mass estimation
            % during the ESTIMATE state
            idx = strcmp(R.states,'ESTIMATE');

            if any(idx)

                mass_error = ...
                    R.mass_true(idx) ...
                    - R.mass_estimated(idx);

                steady_mass_error(i,j) = ...
                    sqrt(mean(mass_error.^2));

            end

        end

    end

end

%% STATISTICAL EVALUATION

success_rate = 100*mean(success,2);

pass_rate = 100*mean(performance_pass,2);

mean_3D = NaN(N,1);
std_3D = NaN(N,1);

mean_z = NaN(N,1);
std_z = NaN(N,1);

mean_mass = NaN(N,1);
std_mass = NaN(N,1);

mean_steady_mass = NaN(N,1);

mean_duration = NaN(N,1);

mean_final_error = NaN(N,1);
mean_delivery_error = NaN(N,1);

min_margin = NaN(N,1);

peak_motor = NaN(N,1);
peak_thrust = NaN(N,1);

for i = 1:N

    valid = logical(success(i,:));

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
            mean(RMSE_mass(i,valid));

        std_mass(i) = ...
            std(RMSE_mass(i,valid));

        mean_duration(i) = ...
            mean(duration(i,valid));

        mean_final_error(i) = ...
            mean(final_error(i,valid));

        mean_delivery_error(i) = ...
            mean(delivery_error(i,valid));

        min_margin(i) = ...
            min(holding_margin(i,valid));

        peak_motor(i) = ...
            max(max_motor(i,valid));

        peak_thrust(i) = ...
            max(max_thrust(i,valid));

    end

    valid_mass = ~isnan(steady_mass_error(i,:));

    if any(valid_mass)

        mean_steady_mass(i) = ...
            mean(steady_mass_error(i,valid_mass));

    end

end

%% NUMERICAL RESULTS

fprintf('\n--- EXPERIMENT 12.2 SUMMARY ---\n\n');

fprintf(['Noise   Success   Pass    ', ...
         '3D RMSE   Z RMSE   Mass RMSE\n']);

for i = 1:N

    fprintf(['%.2f    %6.1f%%   %6.1f%%   ', ...
             '%.5f   %.5f   %.5f\n'], ...
             noise_levels(i), ...
             success_rate(i), ...
             pass_rate(i), ...
             mean_3D(i), ...
             mean_z(i), ...
             mean_mass(i));

end

fprintf('\n--- ADDITIONAL METRICS ---\n\n');

fprintf(['Noise   Steady mass RMSE   ', ...
         'Minimum margin   Duration\n']);

for i = 1:N

    fprintf('%.2f       %.6f          %.5f       %.3f\n', ...
            noise_levels(i), ...
            mean_steady_mass(i), ...
            min_margin(i), ...
            mean_duration(i));

end

fprintf('\nTotal missions: %d\n',N*S);

fprintf('Successful missions: %d\n', ...
        sum(success(:)));

fprintf('Overall mission success rate: %.2f %%\n', ...
        100*mean(success(:)));

fprintf('Overall performance pass rate: %.2f %%\n', ...
        100*mean(performance_pass(:)));

fprintf('Total suction failures: %d\n', ...
        sum(failures(:)));

fprintf('Total motor saturation samples: %d\n', ...
        sum(saturation(:)));

%% REPORT FAILED MISSIONS

fprintf('\n--- FAILED MISSIONS ---\n');

for i = 1:N

    for j = 1:S

        if ~success(i,j)

            R = all_results{i,j};

            fprintf('Noise: %.2f | Seed: %d | %s\n', ...
                    noise_levels(i), ...
                    seeds(j), ...
                    R.abort_reason);

        end

    end

end

%% SAVE EXPERIMENTAL RESULTS

if ~exist('results','dir')
    mkdir('results');
end

save('results/experiment_12_2_v2.mat', ...
     'all_results', ...
     'noise_levels', ...
     'seeds', ...
     'success', ...
     'performance_pass', ...
     'RMSE_3D', ...
     'RMSE_z', ...
     'RMSE_mass', ...
     'steady_mass_error');

summary = [noise_levels', ...
           success_rate, ...
           pass_rate, ...
           mean_3D, ...
           std_3D, ...
           mean_z, ...
           std_z, ...
           mean_mass, ...
           std_mass, ...
           mean_steady_mass, ...
           min_margin, ...
           mean_duration, ...
           mean_final_error, ...
           mean_delivery_error, ...
           peak_motor, ...
           peak_thrust];

fid = fopen('results/experiment_12_2_v2.csv','w');

assert(fid >= 0);

fprintf(fid, ...
    ['Noise_std,Success_rate,Pass_rate,', ...
     'Mean_3D_RMSE,Std_3D_RMSE,', ...
     'Mean_Z_RMSE,Std_Z_RMSE,', ...
     'Mean_mass_RMSE,Std_mass_RMSE,', ...
     'Steady_mass_RMSE,Min_holding_margin,', ...
     'Mean_duration,Mean_final_error,', ...
     'Mean_delivery_error,', ...
     'Peak_motor,Peak_thrust\n']);

fclose(fid);

dlmwrite('results/experiment_12_2.csv', ...
         summary,'-append', ...
         'delimiter',',', ...
         'precision','%.8f');


%% FIGURE 1: TRACKING PERFORMANCE

figure;

subplot(3,1,1);

h = errorbar(noise_levels(:), ...
             mean_3D(:), ...
             std_3D(:), 'bo-');

set(h, 'linewidth', 1.5);

ylabel('3D RMSE (m)');
title('ANKA V3 - Sensor Noise Robustness');
grid on;

subplot(3,1,2);

h = errorbar(noise_levels(:), ...
             mean_z(:), ...
             std_z(:), 'ro-');

set(h, 'linewidth', 1.5);

ylabel('Altitude RMSE (m)');
grid on;

subplot(3,1,3);

h = errorbar(noise_levels(:), ...
             mean_mass(:), ...
             std_mass(:), 'ko-');

set(h, 'linewidth', 1.5);

hold on;

plot(noise_levels, mean_steady_mass, ...
     'bs--', 'LineWidth', 1.5);

ylabel('Mass RMSE (kg)');
xlabel('Acceleration noise std (m/s^2)');

legend('Overall mass RMSE', ...
       'Steady-state mass RMSE');

grid on;


%% FIGURE 2: MISSION SUCCESS

figure;

subplot(2,1,1);

plot(noise_levels,success_rate, ...
     'bo-','LineWidth',1.5);

hold on;

plot(noise_levels,pass_rate, ...
     'rs--','LineWidth',1.5);

ylabel('Success rate (%)');

legend('Mission success','Performance pass');

ylim([0,105]);

grid on;

subplot(2,1,2);

plot(noise_levels,mean_duration, ...
     'bo-','LineWidth',1.5);

ylabel('Mean duration (s)');

xlabel('Acceleration noise std (m/s^2)');

grid on;

%% FIGURE 3: GRIPPER AND ACTUATOR SAFETY

P = parameters();

figure;

subplot(3,1,1);

plot(noise_levels,min_margin, ...
     'bo-','LineWidth',1.5);

hold on;

plot(noise_levels,zeros(1,N),'r--');

ylabel('Holding margin (N)');

legend('Minimum margin','Design limit');

grid on;

subplot(3,1,2);

plot(noise_levels,peak_thrust, ...
     'bo-','LineWidth',1.5);

hold on;

plot(noise_levels,P.Tmax*ones(1,N), ...
     'r--');

ylabel('Maximum thrust (N)');

legend('Actual','Physical limit');

grid on;

subplot(3,1,3);

plot(noise_levels,peak_motor, ...
     'bo-','LineWidth',1.5);

hold on;

plot(noise_levels, ...
     P.omega_max*ones(1,N),'r--');

ylabel('Motor speed (rad/s)');

xlabel('Acceleration noise std (m/s^2)');

legend('Actual','Physical limit');

grid on;

%% FIGURE 4: POSITION ACCURACY

figure;

plot(noise_levels,mean_final_error, ...
     'bo-','LineWidth',1.5);

hold on;

plot(noise_levels,mean_delivery_error, ...
     'rs-','LineWidth',1.5);

plot(noise_levels,0.05*ones(1,N), ...
     'b--');

plot(noise_levels,0.04*ones(1,N), ...
     'r--');

xlabel('Acceleration noise std (m/s^2)');

ylabel('Position error (m)');

title('Final Position and Delivery Accuracy');

legend('Final position error', ...
       'Delivery position error', ...
       'Final position tolerance', ...
       'Delivery tolerance');

grid on;

fprintf('\nSENSOR NOISE EXPERIMENT COMPLETED.\n');

fprintf('Results saved in results/ directory.\n');

