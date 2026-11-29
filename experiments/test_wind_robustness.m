clear; clc; close all;

% Run from the project root or from the experiments folder.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(root);
addpath(fullfile(root,'experiments'));
addpath(fullfile(root,'models'));
addpath(fullfile(root,'controllers'));
addpath(fullfile(root,'estimation'));
addpath(fullfile(root,'mission'));

payload = 0.4;
noise_std = 0.05;
wind_levels = [0 0.25 0.5 1 1.5 2];
seeds = 1:5;
N = numel(wind_levels); S = numel(seeds);
all_results = cell(N,S);
success = false(N,S); performance_pass = false(N,S);
RMSE_3D = NaN(N,S); RMSE_z = NaN(N,S);
mass_RMSE = NaN(N,S); duration = NaN(N,S);
final_error = NaN(N,S); delivery_error = NaN(N,S);
holding_margin = NaN(N,S); max_motor = NaN(N,S);
max_thrust = NaN(N,S); peak_wind = NaN(N,S);
failures = zeros(N,S); saturation = zeros(N,S);

for i = 1:N
  for j = 1:S
    fprintf('\nWind %.2f N | Seed %d\n',wind_levels(i),seeds(j));
    R = run_autonomous_mission_v3(payload,noise_std,seeds(j),false,wind_levels(i));
    all_results{i,j} = R;
    success(i,j) = R.success;
    performance_pass(i,j) = R.performance_pass;
    failures(i,j) = R.suction_failures;
    saturation(i,j) = R.motor_saturation;
    holding_margin(i,j) = R.min_holding_margin;
    max_motor(i,j) = R.max_motor_speed;
    max_thrust(i,j) = R.max_thrust;
    peak_wind(i,j) = R.max_wind_force;
    if R.success
      RMSE_3D(i,j) = R.RMSE_3D;
      RMSE_z(i,j) = R.RMSE_z;
      mass_RMSE(i,j) = R.mass_RMSE;
      duration(i,j) = R.duration;
      final_error(i,j) = R.final_position_error;
      delivery_error(i,j) = R.delivery_error;
    end
  end
end
success_rate = 100*mean(success,2);
pass_rate = 100*mean(performance_pass,2);
mean_3D = NaN(N,1); std_3D = mean_3D;
mean_z = mean_3D; std_z = mean_3D; mean_mass = mean_3D;
mean_duration = mean_3D; mean_final = mean_3D; mean_delivery = mean_3D;
min_margin = mean_3D;
for i = 1:N
  v = success(i,:);
  if any(v)
    mean_3D(i) = mean(RMSE_3D(i,v));
    std_3D(i) = std(RMSE_3D(i,v));
    mean_z(i) = mean(RMSE_z(i,v));
    std_z(i) = std(RMSE_z(i,v));
    mean_mass(i) = mean(mass_RMSE(i,v));
    mean_duration(i) = mean(duration(i,v));
    mean_final(i) = mean(final_error(i,v));
    mean_delivery(i) = mean(delivery_error(i,v));
  end
  v = isfinite(holding_margin(i,:));
  if any(v), min_margin(i) = min(holding_margin(i,v)); end
end
peak_motor = max(max_motor,[],2);
peak_thrust = max(max_thrust,[],2);
max_wind = max(peak_wind,[],2);
fprintf('\n--- EXPERIMENT 12.3 SUMMARY ---\n');
fprintf('Wind(N) Success(%%) Pass(%%) 3D_RMSE Z_RMSE Mass_RMSE Peak_wind Min_margin Duration\n');
summary = [wind_levels(:),success_rate,pass_rate,mean_3D,mean_z,mean_mass,max_wind,min_margin,mean_duration];
for i=1:N
  fprintf('%7.2f %10.1f %7.1f %8.5f %8.5f %9.5f %9.5f %10.5f %8.3f\n',summary(i,:));
end
fprintf('\nSuccessful missions: %d/%d\n',sum(success(:)),N*S);
fprintf('Overall success rate: %.2f %%\n',100*mean(success(:)));
fprintf('Overall performance pass rate: %.2f %%\n',100*mean(performance_pass(:)));
fprintf('Total suction failures: %d\n',sum(failures(:)));
fprintf('Total motor saturation samples: %d\n',sum(saturation(:)));
fprintf('\n--- FAILED MISSIONS ---\n');
for i=1:N
  for j=1:S
    if ~success(i,j)
      fprintf('Wind %.2f N | Seed %d | %s\n',wind_levels(i),seeds(j),all_results{i,j}.abort_reason);
    end
  end
end
out = fullfile(root,'results');
if ~exist(out,'dir'), mkdir(out); end
save(fullfile(out,'experiment_12_3.mat'),'all_results','wind_levels','seeds','success','performance_pass','RMSE_3D','RMSE_z','mass_RMSE','holding_margin','max_motor','max_thrust','peak_wind','failures','saturation','duration','final_error','delivery_error');
summary = [wind_levels(:),success_rate,pass_rate,mean_3D,std_3D,mean_z,std_z,mean_mass,min_margin,mean_duration,mean_final,mean_delivery,peak_motor,peak_thrust,max_wind];
file = fullfile(out,'experiment_12_3.csv');
fid = fopen(file,'w'); assert(fid>=0);
fprintf(fid,'Wind_amplitude_N,Success_rate,Pass_rate,Mean_3D_RMSE,Std_3D_RMSE,Mean_Z_RMSE,Std_Z_RMSE,Mean_mass_RMSE,Min_holding_margin,Mean_duration,Mean_final_error,Mean_delivery_error,Peak_motor,Peak_thrust,Peak_wind_force\n');
fclose(fid);
dlmwrite(file,summary,'-append','delimiter',',','precision','%.8f');

% NaN means no successful mission (or no airborne payload for margin).
% Set errorbar properties separately for Octave compatibility.
x = wind_levels(:);
figure;
subplot(3,1,1); h=errorbar(x,mean_3D,std_3D,'bo-'); set(h,'linewidth',1.5); ylabel('3D RMSE (m)'); title('ANKA V3 - Wind Robustness (completed missions)'); grid on;
subplot(3,1,2); h=errorbar(x,mean_z,std_z,'ro-'); set(h,'linewidth',1.5); ylabel('Altitude RMSE (m)'); grid on;
subplot(3,1,3); plot(x,mean_mass,'ko-','linewidth',1.5); ylabel('Mass RMSE (kg)'); xlabel('Wind amplitude limit (N)'); grid on;
figure;
subplot(2,1,1); plot(x,success_rate,'bo-',x,pass_rate,'rs--','linewidth',1.5); ylabel('Success rate (%)'); legend('Mission success','Performance pass'); ylim([0 105]); grid on;
subplot(2,1,2); plot(x,mean_duration,'bo-','linewidth',1.5); ylabel('Completed mission duration (s)'); xlabel('Wind amplitude limit (N)'); grid on;
P=parameters();
figure;
subplot(3,1,1); plot(x,min_margin,'bo-',x,zeros(N,1),'r--','linewidth',1.5); ylabel('Holding margin (N)'); legend('Minimum airborne margin','Design limit'); grid on;
subplot(3,1,2); plot(x,peak_thrust,'bo-',x,P.Tmax*ones(N,1),'r--','linewidth',1.5); ylabel('Maximum thrust (N)'); legend('Actual','Limit'); grid on;
subplot(3,1,3); plot(x,peak_motor,'bo-',x,P.omega_max*ones(N,1),'r--','linewidth',1.5); ylabel('Motor speed (rad/s)'); xlabel('Wind amplitude limit (N)'); legend('Actual','Limit'); grid on;
figure;
plot(x,mean_final,'bo-',x,mean_delivery,'rs-',x,0.05*ones(N,1),'b--',x,0.04*ones(N,1),'r--','linewidth',1.5);
xlabel('Wind amplitude limit (N)'); ylabel('Position error (m)'); title('Completed Mission Position and Release Accuracy'); legend('Final position','Release position','Final tolerance','Release tolerance'); grid on;
fprintf('\nWIND ROBUSTNESS EXPERIMENT COMPLETED.\nResults saved in %s\n',out);
