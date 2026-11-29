
clear;
clc;
close all;

addpath(genpath(pwd));

%% EXPERIMENT SETTINGS

payload = 0.4;
noise_std = 0.05;
seed = 1;

wind_amplitude = 1.0;

tau_values = [0.02, 0.04, 0.08, 0.12];

kp_values = [1.0, 1.5, 2.0];

kd_values = [1.0, 1.25, 1.5];

N = length(tau_values) ...
    * length(kp_values) ...
    * length(kd_values);

summary = NaN(N,13);

all_results = cell(N,1);

n = 0;

%% PARAMETER SWEEP

for i = 1:length(tau_values)

    for j = 1:length(kp_values)

        for k = 1:length(kd_values)

            n = n + 1;

            tau = tau_values(i);
            kp = kp_values(j);
            kd = kd_values(k);

            fprintf('\n================================\n');
            fprintf('TUNING TEST %d / %d\n',n,N);
            fprintf('DOB tau: %.3f s\n',tau);
            fprintf('Kp scale: %.2f\n',kp);
            fprintf('Kd scale: %.2f\n',kd);

            R = run_autonomous_mission_v5_1( ...
                payload, noise_std, seed, false, ...
                wind_amplitude, tau, kp, kd);

            all_results{n} = R;

            summary(n,:) = [ ...
                tau, ...
                kp, ...
                kd, ...
                R.success, ...
                R.performance_pass, ...
                R.duration, ...
                R.RMSE_3D, ...
                R.final_position_error, ...
                R.final_velocity, ...
                R.wind_control_RMSE, ...
                R.motor_saturation, ...
                R.suction_failures, ...
                R.min_holding_margin];

        end

    end

end

%% PRINT SUMMARY

fprintf('\n--- DOB TUNING SUMMARY ---\n');

fprintf(['Tau    Kp     Kd    Success   Pass   ', ...
         'RMSE     Final error\n']);

for i = 1:N

    fprintf(['%.3f  %.2f  %.2f     %d        %d    ', ...
             '%.5f   %.5f\n'], ...
             summary(i,1), ...
             summary(i,2), ...
             summary(i,3), ...
             summary(i,4), ...
             summary(i,5), ...
             summary(i,7), ...
             summary(i,8));

end

%% SELECT SUCCESSFUL CONFIGURATIONS

valid = find(summary(:,5) == 1);

fprintf('\nTotal configurations: %d\n',N);

fprintf('Successful missions: %d\n', ...
        sum(summary(:,4)));

fprintf('Performance passes: %d\n', ...
        length(valid));

if ~isempty(valid)

    [~,local_idx] = min(summary(valid,7));

    best_idx = valid(local_idx);

    best = summary(best_idx,:);

    fprintf('\n--- BEST PASSING CONFIGURATION ---\n');

    fprintf('DOB tau: %.4f s\n',best(1));
    fprintf('Kp scale: %.4f\n',best(2));
    fprintf('Kd scale: %.4f\n',best(3));

    fprintf('Mission duration: %.4f s\n',best(6));

    fprintf('3D RMSE: %.6f m\n',best(7));

    fprintf('Final position error: %.6f m\n', ...
            best(8));

    fprintf('Control-time wind RMSE: %.6f N\n', ...
            best(10));

else

    best_idx = NaN;

    fprintf('\nNo configuration passed all criteria.\n');

end

%% SAVE RESULTS

if ~exist('results','dir')
    mkdir('results');
end

save('results/experiment_12_3_3.mat', ...
     'summary', 'all_results', ...
     'best_idx', 'wind_amplitude');

fid = fopen( ...
    'results/experiment_12_3_3.csv','w');

assert(fid >= 0);

fprintf(fid, ...
    ['Tau,Kp_scale,Kd_scale,Success,Pass,', ...
     'Duration,RMSE_3D,Final_error,', ...
     'Final_velocity,Wind_control_RMSE,', ...
     'Motor_saturation,Suction_failures,', ...
     'Holding_margin\n']);

fclose(fid);

dlmwrite( ...
    'results/experiment_12_3_3.csv', ...
    summary, '-append', ...
    'delimiter', ',', ...
    'precision', '%.8f');

%% FIGURE 1: SUCCESSFUL CONFIGURATIONS

figure;

scatter3(summary(:,1), ...
         summary(:,2), ...
         summary(:,3), ...
         80, summary(:,5), 'filled');

xlabel('DOB time constant (s)');
ylabel('Kp scale');
zlabel('Kd scale');

title('ANKA - DOB Parameter Sensitivity');

caxis([0,1]);
colorbar;
grid on;
view(3);

%% FIGURE 2: TRACKING PERFORMANCE

figure;

passed = summary(:,5) == 1;

bar(summary(:,7));

hold on;

plot(find(passed), ...
     summary(passed,7), ...
     'go', 'MarkerSize',8, ...
     'LineWidth',2);

xlabel('Configuration index');
ylabel('3D RMSE (m)');

title('DOB Tuning - Tracking Performance');

legend('All configurations', ...
       'Passing configurations');

grid on;

%% FIGURE 3: OBSERVER PERFORMANCE

figure;

plot(summary(:,10), ...
     'bo-', 'LineWidth',1.5);

xlabel('Configuration index');

ylabel('Control-time force RMSE (N)');

title('Disturbance Estimation Performance');

grid on;

fprintf('\nDOB TUNING EXPERIMENT COMPLETED.\n');

