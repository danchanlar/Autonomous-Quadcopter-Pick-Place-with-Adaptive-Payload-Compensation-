
clear;
clc;
close all;

addpath('experiments');
addpath('models');
addpath('controllers');
addpath('estimation');
addpath('mission');

%% EXPERIMENT PARAMETERS

payloads = [0.1, 0.2, 0.3, 0.4, 0.5];

noise_std = 0.05;

seed = 1;

N = length(payloads);

%% DATA STORAGE

success = zeros(1,N);
performance_pass = zeros(1,N);

duration = zeros(1,N);

RMSE_3D = zeros(1,N);
RMSE_z = zeros(1,N);
RMSE_mass = zeros(1,N);

final_error = zeros(1,N);
delivery_error = zeros(1,N);

holding_margin = zeros(1,N);

max_motor = zeros(1,N);
max_thrust = zeros(1,N);

failures = zeros(1,N);
saturation = zeros(1,N);

all_results = cell(1,N);

%% EXECUTE ALL MISSIONS

for i = 1:N

    fprintf('\n==================================\n');

    fprintf('PAYLOAD TEST %d / %d\n',i,N);

    fprintf('Unknown payload: %.2f kg\n', ...
            payloads(i));

    fprintf('==================================\n');

    R = run_autonomous_mission( ...
        payloads(i),noise_std,seed,false);

    all_results{i} = R;

    success(i) = R.success;

    performance_pass(i) = R.performance_pass;

    duration(i) = R.duration;

    RMSE_3D(i) = R.RMSE_3D;

    RMSE_z(i) = R.RMSE_z;

    RMSE_mass(i) = R.mass_RMSE;

    final_error(i) = R.final_position_error;

    delivery_error(i) = R.delivery_error;

    holding_margin(i) = R.min_holding_margin;

    max_motor(i) = R.max_motor_speed;

    max_thrust(i) = R.max_thrust;

    failures(i) = R.suction_failures;

    saturation(i) = R.motor_saturation;

end

%% SUMMARY TABLE

fprintf('\n--- EXPERIMENT 12.1 SUMMARY ---\n\n');

fprintf(['Payload  Success  Pass  Duration  ', ...
         '3D RMSE  Mass RMSE  Margin\n']);

for i = 1:N

    fprintf(['%.2f kg    %d       %d    %7.3f   ', ...
             '%.5f   %.5f    %.4f\n'], ...
            payloads(i), ...
            success(i), ...
            performance_pass(i), ...
            duration(i), ...
            RMSE_3D(i), ...
            RMSE_mass(i), ...
            holding_margin(i));

end

fprintf('\nMission success rate: %.2f %%\n', ...
        100*mean(success));

fprintf('Performance pass rate: %.2f %%\n', ...
        100*mean(performance_pass));

fprintf('Total suction failures: %d\n', ...
        sum(failures));

fprintf('Total motor saturation samples: %d\n', ...
        sum(saturation));

%% SAVE RESULTS

if ~exist('results','dir')

    mkdir('results');

end

save('results/experiment_12_1.mat', ...
     'all_results','payloads');

summary = [payloads',success', ...
           performance_pass',duration', ...
           RMSE_3D',RMSE_z',RMSE_mass', ...
           final_error',delivery_error', ...
           holding_margin',max_motor', ...
           max_thrust',failures',saturation'];

fid = fopen('results/experiment_12_1.csv','w');

assert(fid >= 0);

fprintf(fid, ...
    ['Payload_kg,Success,Performance_pass,', ...
     'Duration_s,RMSE_3D_m,RMSE_Z_m,', ...
     'Mass_RMSE_kg,Final_error_m,', ...
     'Delivery_error_m,Holding_margin_N,', ...
     'Max_motor_rad_s,Max_thrust_N,', ...
     'Failures,Saturation\n']);

fclose(fid);

dlmwrite('results/experiment_12_1.csv', ...
         summary,'-append', ...
         'delimiter',',','precision','%.8f');

%% FIGURE 1: TRACKING PERFORMANCE

figure;

subplot(2,1,1);

plot(payloads,RMSE_3D,'bo-', ...
     'LineWidth',1.5);

hold on;

plot(payloads,RMSE_z,'rs-', ...
     'LineWidth',1.5);

ylabel('RMSE (m)');

legend('3D RMSE','Altitude RMSE');

title('ANKA V3 - Payload Robustness');

grid on;

subplot(2,1,2);

plot(payloads,RMSE_mass,'ko-', ...
     'LineWidth',1.5);

xlabel('Unknown payload mass (kg)');

ylabel('Mass RMSE (kg)');

grid on;

%% FIGURE 2: GRIPPER PERFORMANCE

figure;

plot(payloads,holding_margin, ...
     'bo-','LineWidth',1.5);

hold on;

plot(payloads,zeros(size(payloads)), ...
     'r--','LineWidth',1.5);

xlabel('Unknown payload mass (kg)');

ylabel('Minimum holding margin (N)');

title('Vacuum Gripper Safety Reserve');

legend('Holding margin','Design limit');

grid on;

%% FIGURE 3: ACTUATOR PERFORMANCE

figure;

subplot(2,1,1);

plot(payloads,max_thrust,'bo-', ...
     'LineWidth',1.5);

hold on;

P = parameters();

plot(payloads,P.Tmax*ones(size(payloads)), ...
     'r--');

ylabel('Maximum thrust (N)');

legend('Actual','Physical limit');

grid on;

subplot(2,1,2);

plot(payloads,max_motor,'bo-', ...
     'LineWidth',1.5);

hold on;

plot(payloads, ...
     P.omega_max*ones(size(payloads)), ...
     'r--');

ylabel('Motor speed (rad/s)');

xlabel('Unknown payload mass (kg)');

legend('Actual','Physical limit');

grid on;

%% FIGURE 4: MISSION PERFORMANCE

figure;

subplot(3,1,1);

bar(payloads,success);

ylim([0,1.2]);

ylabel('Mission success');

grid on;

subplot(3,1,2);

plot(payloads,duration,'bo-', ...
     'LineWidth',1.5);

ylabel('Duration (s)');

grid on;

subplot(3,1,3);

plot(payloads,final_error,'bo-', ...
     'LineWidth',1.5);

hold on;

plot(payloads,delivery_error,'rs-', ...
     'LineWidth',1.5);

xlabel('Unknown payload mass (kg)');

ylabel('Position error (m)');

legend('Final position','Delivery position');

grid on;

fprintf('\nROBUSTNESS EXPERIMENT COMPLETED.\n');

fprintf('Results saved in results/ directory.\n');

