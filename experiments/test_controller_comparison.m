% Experiment 12.4: run from the project root. Preserves earlier files.
clear; clc; close all;
addpath(genpath(pwd));
labels = {'Fixed XYZ PID','Adaptive XYZ PID','PD V3','XY PID V4','DOB V5','Tuned DOB V5.1'};
scenarios = {'Nominal','Heavy payload','Sensor noise','Wind','Combined'};
% Columns: payload kg, acceleration noise std m/s^2, wind limit N
conditions = [0.4 0 0; 0.5 0 0; 0.4 0.5 0; 0.4 0.05 0.5; 0.5 0.2 0.5];
seeds = 101:103;
C = numel(labels); A = size(conditions,1); S = numel(seeds);
all_results = cell(C,A,S); rows = NaN(C*A*S,17); n=0;
if ~exist('results','dir'), mkdir('results'); end
for a=1:A
  for c=1:C
    for j=1:S
      n=n+1;
      fprintf('\nComparison %d/%d: %s | %s | seed %d\n',n,C*A*S,labels{c},scenarios{a},seeds(j));
      R=run_mission_comparison(conditions(a,1),conditions(a,2),seeds(j),false,conditions(a,3),c);
      all_results{c,a,j}=R;
      rows(n,:)=[c,a,seeds(j),conditions(a,:),R.success,R.performance_pass,R.duration,R.RMSE_3D,R.final_position_error,R.delivery_error,R.min_holding_margin,R.motor_saturation,R.suction_failures,R.max_motor_speed,R.max_thrust];
    end
  end
  save('results/experiment_12_4_checkpoint.mat','rows','all_results','labels','scenarios','conditions','seeds','n');
end
success=NaN(A,C); pass=success; duration=success; rmse=success; delivery=success; attempted_rmse=success;
for a=1:A
  for c=1:C
    r=rows(rows(:,1)==c & rows(:,2)==a,:);
    success(a,c)=100*mean(r(:,7)); pass(a,c)=100*mean(r(:,8));
    attempted_rmse(a,c)=mean(r(:,10));
    ok=r(:,7)==1;
    if any(ok)
      duration(a,c)=mean(r(ok,9)); rmse(a,c)=mean(r(ok,10)); delivery(a,c)=mean(r(ok,12));
    end
  end
end
save('results/experiment_12_4.mat','rows','all_results','labels','scenarios','conditions','seeds','success','pass','duration','rmse','delivery','attempted_rmse');
fid=fopen('results/experiment_12_4.csv','w'); assert(fid>=0);
fprintf(fid,'Controller,Scenario,Seed,Payload,Noise,Wind,Success,Pass,Duration,Attempt_RMSE,Final_error,Delivery_error,Holding_margin,Motor_saturation,Suction_failures,Peak_motor,Peak_thrust\n'); fclose(fid);
dlmwrite('results/experiment_12_4.csv',rows,'-append','delimiter',',','precision','%.9g');
fprintf('\n--- EXPERIMENT 12.4 SUMMARY ---\n');
for c=1:C
 fprintf('%s: %d/%d missions, %d performance passes\n',labels{c},sum(rows(rows(:,1)==c,7)),A*S,sum(rows(rows(:,1)==c,8)));
 for a=1:A
  fprintf('  %s: %.0f%% success | %.0f%% pass | RMSE %.5f m | duration %.2f s\n',scenarios{a},success(a,c),pass(a,c),rmse(a,c),duration(a,c));
 end
end
fprintf('\n--- FAILED MISSIONS ---\n');
for a=1:A, for c=1:C, for j=1:S
 R=all_results{c,a,j}; if ~R.success, fprintf('%s | %s | seed %d | %s\n',labels{c},scenarios{a},seeds(j),R.abort_reason); end
end, end, end
metrics={success,pass,rmse,duration,delivery,attempted_rmse};
ylabels={'Mission success (%)','Performance pass (%)','Completed 3D RMSE (m)','Completed duration (s)','Completed delivery error (m)','Attempted 3D RMSE (m)'};
for q=1:numel(metrics)
 figure; bar(metrics{q}); set(gca,'xtick',1:A,'xticklabel',scenarios); ylabel(ylabels{q}); title(['ANKA 12.4 - ',ylabels{q}]); legend(labels,'location','northwest'); grid on;
 if q<=2, ylim([0 105]); end
end
