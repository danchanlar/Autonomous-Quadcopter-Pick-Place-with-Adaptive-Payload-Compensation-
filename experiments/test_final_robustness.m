% ANKA V3 - Experiment 12.6. Run from the project root or experiments folder.
function test_final_robustness()
clc; close all;
root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(root));
folder = fullfile(root,'results','experiment_12_6');
if ~exist(folder,'dir'), mkdir(folder); end
masses = [0.15 0.30 0.45]; noises = [0.05 0.20 0.50];
winds = [0 0.25 0.50]; seeds = [201 202 203];
[M,N,W,S] = ndgrid(masses,noises,winds,seeds);
design = [M(:),N(:),W(:),S(:)];
% Repeated seeds across conditions form matched blocks.
fields = {'success','performance_pass','duration','RMSE_3D','RMSE_z', ...
 'mass_RMSE','wind_RMSE','wind_control_RMSE','final_position_error', ...
 'delivery_error','final_velocity','min_holding_margin','max_motor_speed', ...
 'max_thrust','motor_saturation','suction_failures','retry_count', ...
 'attempt_count','payload_loss','ground_violation','recovery_verified','max_wind_force'};
K = size(design,1); A = NaN(K,numel(fields)); R = cell(K,1);
reason = cell(K,1); state = cell(K,1); recovery = cell(K,1);
for k = 1:K
    d = design(k,:);
    fprintf('\nMISSION %d/%d | mass %.2f | noise %.2f | wind %.2f | seed %d\n',k,K,d);
    % Stop on software errors; do not count them as physical mission failures.
    a = run_mission_retries(d(1),d(2),d(4),false,d(3),0);
    assert(strcmp(a.controller,'Tuned DOB V5.1') && a.max_retries == 2);
    for j=1:numel(fields), A(k,j)=double(a.(fields{j})); end
    R{k}=a; reason{k}=a.abort_reason; state{k}=a.final_state; recovery{k}=a.recovery_status;
    save(fullfile(folder,'checkpoint.mat'),'R','A','design','fields','reason','state','recovery','k','-mat7-binary');
end
success = A(:,1)==1; pass = A(:,2)==1;
fprintf('\n--- EXPERIMENT 12.6 SUMMARY ---\n');
fprintf('Completed: %d/%d (%.2f%%)\n',sum(success),K,100*mean(success));
fprintf('Performance passes: %d/%d (%.2f%%)\n',sum(pass),K,100*mean(pass));
fprintf('Missions with retries: %d\n',sum(A(:,17)>0));
fprintf('Suction failure samples: %d | Motor saturation samples: %d\n',sum(A(:,16)),sum(A(:,15)));
fprintf('Payload loss missions: %d | Ground violation missions: %d\n',sum(A(:,19)>0),sum(A(:,20)>0));
fid=fopen(fullfile(folder,'missions.csv'),'w'); assert(fid>=0);
fprintf(fid,'payload_kg,noise_std,wind_limit_N,seed');
for j=1:numel(fields), fprintf(fid,',%s',fields{j}); end
fprintf(fid,',final_state,abort_reason,recovery_status\n');
for k=1:K
    fprintf(fid,'%.6g,%.6g,%.6g,%d',design(k,:)); fprintf(fid,',%.10g',A(k,:));
    fprintf(fid,',"%s","%s","%s"\n',state{k},strrep(reason{k},'"','""'),recovery{k});
end
fclose(fid);
% Per-condition results: no success-only selection for attempted metrics.
C = zeros(27,3); B = NaN(27,7); n=0;
for m=masses, for q=noises, for w=winds
    n=n+1; C(n,:)=[m q w]; mask=design(:,1)==m & design(:,2)==q & design(:,3)==w;
    done=mask & success;
    B(n,:)=[sum(mask),sum(done),sum(mask & pass),mean(A(mask,4)), ...
        finite_mean(A(done,4)),finite_sd(A(done,4)),finite_mean(A(done,3))];
end; end; end
fid=fopen(fullfile(folder,'conditions.csv'),'w'); assert(fid>=0);
fprintf(fid,'payload_kg,noise_std,wind_limit_N,n,successes,passes,attempted_rmse_mean,completed_rmse_mean,completed_rmse_sd,completed_duration_mean\n');
for k=1:27, fprintf(fid,'%.8g,%.8g,%.8g,%d,%d,%d,%.8g,%.8g,%.8g,%.8g\n',[C(k,:) B(k,:)]); end
fclose(fid);
% Descriptive statistics for both populations; NaN means not applicable.
fid=fopen(fullfile(folder,'statistics.csv'),'w'); assert(fid>=0);
fprintf(fid,'population,metric,n,mean,sd,min,max\n');
for g=1:2
    if g==1, mask=true(K,1); label='attempted'; else, mask=success; label='completed'; end
    fprintf('\n%s missions: metric | n | mean | SD | min | max\n',label);
    for j=3:14
        x=A(mask,j); x=x(isfinite(x));
        if isempty(x), v=[0 NaN NaN NaN NaN]; else, v=[numel(x),mean(x),finite_sd(x),min(x),max(x)]; end
        fprintf('%s | %d | %.6g | %.6g | %.6g | %.6g\n',fields{j},v);
        fprintf(fid,'%s,%s,%d,%.10g,%.10g,%.10g,%.10g\n',label,fields{j},v);
    end
end
fclose(fid);
fprintf('\n--- FAILED MISSIONS ---\n');
for k=find(~success)', fprintf('mass %.2f noise %.2f wind %.2f seed %d | %s | %s\n',design(k,:),reason{k},recovery{k}); end
save(fullfile(folder,'final_results.mat'),'R','A','design','fields','reason','state','recovery','C','B','-mat7-binary');
% Figures: marginal rates and conditional success heatmaps.
figure(1);
levels={masses,noises,winds}; names={'Payload (kg)','Noise std (m/s^2)','Wind limit (N)'};
for j=1:3
    rates=zeros(3,2);
    for i=1:3, mask=design(:,j)==levels{j}(i); rates(i,:) = 100*[mean(success(mask)),mean(pass(mask))]; end
    subplot(1,3,j); bar(levels{j},rates); ylim([0 105]); grid on; xlabel(names{j}); ylabel('Rate (%)');
    if j==1, legend('Success','Pass'); end
end
figure(2);
for i=1:3
    h=zeros(3,3);
    for j=1:3, for k=1:3
        mask=design(:,1)==masses(i) & design(:,2)==noises(j) & design(:,3)==winds(k);
        h(j,k)=100*mean(success(mask));
    end; end
    subplot(1,3,i); imagesc(h,[0 100]); axis xy; colorbar;
    set(gca,'XTick',1:3,'XTickLabel',{'0','0.25','0.50'},'YTick',1:3,'YTickLabel',{'0.05','0.20','0.50'});
    xlabel('Wind (N)'); ylabel('Noise std'); title(sprintf('Payload %.2f kg',masses(i)));
end
figure(3);
for j=1:3
    mu=NaN(3,2); sd=mu;
    for i=1:3
        mask=design(:,j)==levels{j}(i); x=A(mask,4); y=A(mask & success,4);
        mu(i,:)=[finite_mean(x),finite_mean(y)]; sd(i,:)=[finite_sd(x),finite_sd(y)];
    end
    subplot(1,3,j); hold on;
    plot(levels{j},mu(:,1),'ko-'); plot(levels{j},mu(:,2),'bs-');
    for g=1:2
        valid=isfinite(mu(:,g)) & isfinite(sd(:,g)); xx=levels{j}(:);
        if any(valid), errorbar(xx(valid),mu(valid,g),sd(valid,g),'~'); end
    end
    grid on; xlabel(names{j}); ylabel('3D RMSE (m)'); if j==1, legend('Attempted','Completed'); end
end
figure(4);
for j=1:3
    subplot(3,1,j); mask=success; cols=[3 10 12]; col=cols(j);
    plot(find(mask),A(mask,col),'bo'); grid on; xlabel('Mission index');
    labels={'Duration (s)','Delivery error (m)','Holding margin (N)'}; ylabel(labels{j});
end
fprintf('\nResults saved in %s\n',folder);

end

function y=finite_mean(x)
    x=x(isfinite(x)); if isempty(x), y=NaN; else, y=mean(x); end
end
function y=finite_sd(x)
    x=x(isfinite(x)); if numel(x)<2, y=NaN; else, y=std(x); end
end
