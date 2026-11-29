function animate_mission_recovery(R, speed, scenario)
    if nargin < 3, scenario = 'Failure and recovery'; end
    % Replay recorded ANKA mission data without modifying the simulation.
    if nargin < 2, speed = 2; end
    assert(isscalar(speed) && isfinite(speed) && speed > 0);
    t = R.t(:)';
    N = numel(t);
    assert(N >= 1 && all(isfinite(t)) && all(diff(t)>0));
    assert(isequal(size(R.X),[12 N]));
    assert(isequal(size(R.reference),[3 N]));
    assert(isequal(size(R.object),[3 N]));
    assert(isequal(size(R.motor_speeds),[4 N]));
    assert(numel(R.attached)==N && numel(R.pressure)==N && numel(R.states)==N);
    P = parameters();
    p = R.X(1:3,:);
    q = R.reference;
    o = R.object;
    allpos = [p q o P.home(:) P.pickup_top(:) P.delivery_top(:)];
    assert(all(isfinite(allpos(:))), 'Nonfinite position in mission logs');
    lo = min(allpos,[],2)-0.65;
    hi = max(allpos,[],2)+0.65;
    lo(3)=min(0,lo(3));
    f = figure('Name','ANKA V3 - Failure and recovery','Color','w', ...
               'Position',[40 40 1320 800]);
    ax = axes('Parent',f,'Position',[0.06 0.12 0.52 0.77]);
    hold on; grid on; axis equal;
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    view(42,25);
    axis([lo(1) hi(1) lo(2) hi(2) lo(3) hi(3)]);
    axis manual;
    [gx,gy] = meshgrid(linspace(lo(1),hi(1),18),linspace(lo(2),hi(2),18));
    surf(gx,gy,zeros(size(gx)),'FaceColor',[0.91 0.93 0.95], ...
         'EdgeColor',[0.79 0.82 0.85]);
    % Platform tops match the configured object support elevation.
    platform(P.pickup_top,P.object_height,[0.18 0.55 0.37]);
    platform(P.delivery_top,P.object_height,[0.75 0.45 0.12]);
    text(P.pickup_top(1),P.pickup_top(2),P.pickup_top(3)+0.18,'PICKUP');
    text(P.delivery_top(1),P.delivery_top(2),P.delivery_top(3)+0.18,'DELIVERY');
    home = plot3(P.home(1),P.home(2),P.home(3),'go','MarkerSize',10,'LineWidth',2);
    ref = plot3(q(1,:),q(2,:),q(3,:),'k--','LineWidth',1.1);
    trail = plot3(p(1,1),p(2,1),p(3,1),'b','LineWidth',1.6);
    objtrail = plot3(o(1,1),o(2,1),o(3,1),'r','LineWidth',1.2);
    H = draw_quadcopter_3d(p(:,1),R.X(4:6,1));
    % Correct visual cup endpoint to match model rather than schematic length.
    a = 0.10; b = 0.10; c = P.object_height/2;
    V = box_vertices(a,b,c);
    F = [1 2 3 4;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8];
    obj = patch('Vertices',V'+o(:,1)','Faces',F,'FaceColor',[0.9 0.46 0.12], ...
                'EdgeColor',[0.3 0.2 0.1]);
    legend([ref trail objtrail home],{'Reference','Drone path','Payload path','Home'},'Location','northeast');
    % Choose frames by simulation time, not by assuming a fixed integration step.
    frame_times = t(1):speed/25:t(end);
    attempts = double(R.attempt_history(:)');
    faults = double(R.retry_fault_active(:)');
    retries = double(R.retry_history(:)');
    assert(all([numel(attempts),numel(faults),numel(retries)]==N));
    state_changes = strcmp(R.states(1:end-1),R.states(2:end));
    changes = find(diff(attempts)~=0 | diff(faults)~=0 | diff(retries)~=0 | ...
                   ~state_changes(:)');
    ix = unique([interp1_safe(t,frame_times), changes, changes+1, N]);
    % Rotor phase deliberately slowed for visible playback; not physical RPM.
    phase = cumtrapz(t,R.motor_speeds,2)*0.035;
    % Telemetry uses the same recorded samples as the 3D scene.
    err = sqrt(sum((p-q).^2,1));
    vel = sqrt(sum(R.X(7:9,:).^2,1));
    pressure = R.pressure(:)'/1000;
    mass = R.mass_estimated(:)';
    wind = sqrt(sum(R.wind_force.^2,1));
    retries = double(R.retry_history(:)');
    assert(all([numel(mass),numel(wind),numel(retries),numel(pressure)]==N));
    a1 = axes('Parent',f,'Position',[0.65 0.67 0.31 0.15]);
    h1 = stairs(t(1),attempts(1),'b','LineWidth',1.5); hold on;
    hr = stairs(t(1),retries(1),'m--','LineWidth',1.5); grid on;
    ylabel('Count'); title('Pickup attempts and retries');
    legend([h1 hr],{'Attempts','Retries'},'Location','northeast');
    xlim([t(1) max(t(end),t(1)+0.01)]); ylim([-0.1 max(3.3,max(attempts)+0.3)]);
    a2 = axes('Parent',f,'Position',[0.65 0.43 0.31 0.15]);
    h2 = stairs(t(1),faults(1),'r','LineWidth',1.5); grid on;
    ylabel('Fault active'); title('Injected pickup fault');
    xlim([t(1) max(t(end),t(1)+0.01)]); ylim([-0.1 1.2]);
    a3 = axes('Parent',f,'Position',[0.65 0.19 0.31 0.15]);
    h3 = plot(t(1),pressure(1),'b','LineWidth',1.5); grid on;
    ylabel('Vacuum (kPa)'); xlabel('Simulation time (s)'); title('Gripper pressure');
    xlim([t(1) max(t(end),t(1)+0.01)]); ylim([0 max(45,1.1*max(pressure))]);
    status = uicontrol('Parent',f,'Style','text','Units','normalized', ...
        'Position',[0.60 0.015 0.39 0.115],'BackgroundColor',[0.94 0.95 0.97], ...
        'HorizontalAlignment','left','FontSize',10,'String','');
    axes(ax);
    start = tic;
    for k = ix
        if ~ishandle(f), return; end
        H = draw_quadcopter_3d(p(:,k),R.X(4:6,k),H,phase(:,k).*[1;-1;1;-1]);
        A = rotation_matrix(R.X(4,k),R.X(5,k),R.X(6,k));
        ang = linspace(0,2*pi,50);
        cup = A*[0.045*cos(ang);0.045*sin(ang);-P.cup_offset*ones(size(ang))]+p(:,k);
        stem = A*[0 0;0 0;-0.04 -P.cup_offset]+p(:,k);
        set(H.cup,'XData',cup(1,:),'YData',cup(2,:),'ZData',cup(3,:));
        set(H.gripper,'XData',stem(1,:),'YData',stem(2,:),'ZData',stem(3,:));
        if R.attached(k)
            W = A*V+o(:,k);
            color = [0.15 0.65 0.34];
            grip = 'ATTACHED';
        else
            W = V+o(:,k);
            color = [0.9 0.46 0.12];
            grip = 'DETACHED';
        end
        set(obj,'Vertices',W','FaceColor',color);
        set(trail,'XData',p(1,1:k),'YData',p(2,1:k),'ZData',p(3,1:k));
        set(objtrail,'XData',o(1,1:k),'YData',o(2,1:k),'ZData',o(3,1:k));
        axes(ax);
        title({sprintf('%s | %s | %.2f / %.2f s',scenario,R.states{k},t(k),t(end)), ...
               sprintf('Payload: %s | Vacuum: %.1f kPa | Playback: %.1fx',grip,R.pressure(k)/1000,speed)}, ...
               'Interpreter','none');
        set(h1,'XData',t(1:k),'YData',attempts(1:k));
        set(hr,'XData',t(1:k),'YData',retries(1:k));
        set(h2,'XData',t(1:k),'YData',faults(1:k));
        set(h3,'XData',t(1:k),'YData',pressure(1:k));
        state = R.states{k};
        bg = [0.94 0.95 0.97];
        outcome = 'IN PROGRESS';
        if faults(k), bg = [1 0.83 0.83]; outcome = 'FAULT ACTIVE'; end
        if strncmp(state,'RETRY_',6), bg = [1 0.92 0.73]; outcome = 'RETRY IN PROGRESS'; end
        if strcmp(state,'RECOVERY_HOVER'), bg = [1 0.92 0.73]; outcome = 'RECOVERY HOVER'; end
        if k == N
            if R.success
                bg = [0.80 0.95 0.84]; outcome = 'MISSION COMPLETED';
            elseif R.recovery_verified
                bg = [1 0.92 0.73]; outcome = 'MISSION FAILED - HOVER VERIFIED';
            else
                bg = [1 0.83 0.83]; outcome = 'MISSION FAILED - RECOVERY NOT VERIFIED';
            end
        end
        set(status,'BackgroundColor',bg,'String',sprintf([ ...
            '%s\nAttempt: %d | Retries: %d / %d | Fault: %d\n' ...
            'Payload: %s | Altitude: %.2f m | Speed: %.2f m/s\n' ...
            'Tracking error: %.3f m | Vacuum: %.1f kPa'], ...
            outcome,attempts(k),retries(k),R.max_retries,faults(k), ...
            grip,p(3,k),vel(k),err(k),pressure(k)));
        drawnow;
        delay = (t(k)-t(1))/speed-toc(start);
        if delay>0, pause(delay); end
    end
    fprintf('\nReplay completed. Final state: %s | Mission success: %d | Recovery: %s\n',R.states{end},R.success,R.recovery_status);
end

function ix = interp1_safe(t,ft)
    if numel(t)==1, ix=1; else
        ix=round(interp1(t,1:numel(t),ft,'nearest'));
    end
end

function V=box_vertices(a,b,c)
    V=[-a -b -c; a -b -c; a b -c; -a b -c; ...
       -a -b c; a -b c; a b c; -a b c]';
end

function platform(top,h,color)
    % Schematic platform surface at bottom of initially supported object.
    z=top(3)-h;
    x=top(1)+[-0.35 0.35 0.35 -0.35];
    y=top(2)+[-0.35 -0.35 0.35 0.35];
    patch(x,y,z*ones(1,4),color,'EdgeColor',[0.25 0.25 0.25]);
end
