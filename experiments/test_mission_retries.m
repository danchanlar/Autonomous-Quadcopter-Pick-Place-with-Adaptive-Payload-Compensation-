% Experiment 12.5.1: five targeted simulations, one seed.
clear; clc; close all;
root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(root));
labels = {'Nominal','Temporary contact','Permanent contact', ...
          'Temporary pump','Permanent pump'};
R = cell(1,5); pass = false(1,5);
folder = fullfile(root,'results');
if ~exist(folder,'dir'), mkdir(folder); end
for i = 1:5
    fprintf('\nTEST %d: %s\n',i-1,labels{i});
    a = run_mission_retries(0.4,0.05,1,false,0,i-1);
    R{i} = a;
    safe = ~a.payload_loss && ~a.ground_violation && ...
           a.motor_saturation == 0 && a.suction_failures == 0 && ...
           a.retry_count <= 2 && a.attempt_count <= 3;
    if i == 1
        pass(i) = safe && a.performance_pass && a.retry_count == 0 && ...
            a.attempt_count == 1 && isnan(a.fault_time) && ...
            isnan(a.detection_time) && strcmp(a.recovery_status,'NOT_REQUIRED') && ...
            abs(a.duration-57.85) <= 0.01 && abs(a.RMSE_3D-0.035549) <= 1e-6;
    elseif any(i == [2 4])
        pass(i) = safe && a.performance_pass && a.retry_count == 1 && ...
            a.attempt_count == 2 && numel(a.retry_failure_times) == 1 && ...
            isfinite(a.fault_time) && isfinite(a.detection_time);
    else
        pass(i) = safe && ~a.success && a.retry_count == 2 && ...
            a.attempt_count == 3 && numel(a.retry_failure_times) == 3 && ...
            a.attachment_events == 0 && a.release_events == 0 && ...
            a.recovery_verified && isfinite(a.detection_time);
    end
    save(fullfile(folder,'experiment_12_5_1_checkpoint.mat'),'R','labels','pass');
end
fprintf('\n--- EXPERIMENT 12.5.1 SUMMARY ---\n');
fid = fopen(fullfile(folder,'experiment_12_5_1.csv'),'w'); assert(fid>=0);
fprintf(fid,'Case,Scenario,Attempts,Retries,Pickup_timeouts,Mission_success,Performance_pass,Recovery,Scenario_pass,Duration_s,RMSE_m,First_detection_delay_s,Payload_loss,Ground_violation,Motor_saturation\n');
for i=1:5
    a=R{i};
    fprintf('%s | attempts=%d | retries=%d | timeouts=%d | success=%d | recovery=%s | pass=%d | duration=%.2f s\n', ...
        labels{i},a.attempt_count,a.retry_count,numel(a.retry_failure_times),a.success,a.recovery_status,pass(i),a.duration);
    fprintf(fid,'%d,%s,%d,%d,%d,%d,%d,%s,%d,%.6f,%.6f,%.6f,%d,%d,%d\n', ...
        i-1,labels{i},a.attempt_count,a.retry_count,numel(a.retry_failure_times), ...
        a.success,a.performance_pass,a.recovery_status,pass(i),a.duration,a.RMSE_3D, ...
        a.detection_delay,a.payload_loss,a.ground_violation,a.motor_saturation);
end
fclose(fid);
save(fullfile(folder,'experiment_12_5_1.mat'),'R','labels','pass');
fprintf('Scenario acceptance: %d/5\n',sum(pass));
figure;
for i=1:5
    a=R{i}; subplot(5,1,i);
    plot(a.t,a.X(3,:),'b',a.t,a.reference(3,:),'k--'); hold on;
    yl=ylim();
    for j=1:numel(a.retry_times), plot([a.retry_times(j) a.retry_times(j)],yl,'r:'); end
    ylabel('Z (m)'); title(labels{i}); grid on;
end
xlabel('Time (s)');
figure;
for i=1:5
    a=R{i}; subplot(5,1,i);
    stairs(a.t,a.attempt_history,'b','LineWidth',1.3); hold on;
    stairs(a.t,double(a.retry_fault_active),'r--');
    ylim([-0.1 3.3]); ylabel('Count'); title(labels{i}); grid on;
    if i==1, legend('Attempt','Fault active'); end
end
xlabel('Time (s)');
figure;
for i=1:5
    a=R{i}; subplot(5,1,i);
    plot(a.t,a.pressure/1000,'b'); ylabel('kPa'); title(labels{i}); grid on;
end
xlabel('Time (s)');
figure;
flags=zeros(5,3);
for i=1:5, flags(i,:)=[R{i}.success,R{i}.recovery_verified,pass(i)]; end
bar(flags); ylim([0 1.2]); grid on;
set(gca,'XTick',1:5,'XTickLabel',{'Nominal','Temp contact','Perm contact','Temp pump','Perm pump'});
legend('Mission success','Hover verified','Scenario pass');
title('ANKA 12.5.1 - Retry outcomes');
fprintf('Results saved in %s\n',folder);
