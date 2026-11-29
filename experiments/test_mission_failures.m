clear; clc; close all;
root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(root));
labels = {'Nominal','Contact unavailable','Pump unavailable', ...
          'Pump loss in transport','Excessive wind'};
winds = [0 0 0 0 2];
R = cell(1,numel(labels));
folder = fullfile(root,'results');
if ~exist(folder,'dir'), mkdir(folder); end
for i = 1:numel(labels)
    fprintf('\nTEST %d: %s\n',i-1,labels{i});
    R{i} = run_mission_failure(0.4,0.05,1,false,winds(i),i-1);
    save(fullfile(folder,'experiment_12_5_checkpoint.mat'),'R','labels','winds');
end
fprintf('\n--- EXPERIMENT 12.5 SUMMARY ---\n');
fid = fopen(fullfile(folder,'experiment_12_5.csv'),'w');
assert(fid >= 0);
fprintf(fid,'Case,Fault,Injected,Detected,Detection_delay_s,Recovery,Hover_verified,Payload_loss,Mission_success,Final_state,Reason,Duration_s\n');
for i = 1:numel(labels)
    a = R{i};
    fprintf('%s | injected=%d | detected=%d | delay=%.3f s | %s | %s\n', ...
        labels{i},isfinite(a.fault_time),isfinite(a.detection_time), ...
        a.detection_delay,a.recovery_status,a.initial_failure_reason);
    fprintf(fid,'%d,%s,%d,%d,%.6f,%s,%d,%d,%d,%s,"%s",%.6f\n', ...
        i-1,labels{i},isfinite(a.fault_time),isfinite(a.detection_time), ...
        a.detection_delay,a.recovery_status,a.recovery_verified, ...
        a.payload_loss,a.success,a.final_state,a.initial_failure_reason,a.duration);
end
fclose(fid);
save(fullfile(folder,'experiment_12_5.mat'),'R','labels','winds');
figure;
for i = 1:numel(labels)
    a = R{i}; subplot(numel(labels),1,i);
    plot(a.t,sqrt(sum((a.reference-a.X(1:3,:)).^2,1)),'b'); hold on;
    if isfinite(a.detection_time)
        yl = ylim(); plot([a.detection_time a.detection_time],yl,'r--');
    end
    ylabel('Error (m)'); title(labels{i}); grid on;
end
xlabel('Time (s)');
figure;
for i = 1:numel(labels)
    a = R{i}; subplot(numel(labels),1,i);
    plot(a.t,a.pressure/1000,'b'); ylabel('kPa'); title(labels{i}); grid on;
end
xlabel('Time (s)');
figure;
flags = zeros(numel(labels),4);
for i=1:numel(labels)
    a=R{i}; flags(i,:)=[isfinite(a.fault_time),isfinite(a.detection_time),a.recovery_verified,a.success];
end
bar(flags); ylim([0 1.2]); grid on;
set(gca,'XTick',1:numel(labels),'XTickLabel',{'Nominal','Contact','Pump','Transport','Wind'});
legend('Injected','Detected','Hover verified','Mission success');
title('Failure detection and recovery outcomes');
fprintf('\nResults saved in %s\n',folder);
