clear;
clc;
close all;

%% INITIALIZATION

figure('Name', 'ANKA V3 - 3D Visualization', ...
       'Color', 'w');

hold on;
grid on;
axis equal;

xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');

title('ANKA V3 - Quadcopter 3D Visualization');

axis([-1.5 1.5 -1.5 1.5 0 2.5]);

view(35,25);

%% GROUND PLANE

[xg, yg] = meshgrid(-1.5:0.25:1.5);

zg = zeros(size(xg));

surf(xg,yg,zg, ...
    'FaceColor', [0.85 0.85 0.85], ...
    'FaceAlpha', 0.35, ...
    'EdgeColor', [0.75 0.75 0.75]);

%% INITIAL DRONE STATE

position = [0;0;1.2];
eta = [0;0;0];

H = draw_quadcopter_3d(position, eta);

%% SIMULATION TIME

dt = 0.04;

t = 0:dt:20;

rotor_angle = zeros(4,1);

%% ANIMATION LOOP

for k = 1:length(t)

    if ~ishandle(H.body)
        break;
    end

    tk = t(k);

    % Translation

    position = [ ...
        0.6*sin(0.5*tk);
        0.6*sin(0.3*tk);
        1.3 + 0.25*sin(0.7*tk)];

    % Attitude

    roll  = (12*pi/180)*sin(tk);

    pitch = (10*pi/180)*sin(0.7*tk);

    yaw   = 0.3*tk;

    eta = [roll; pitch; yaw];

    % Visual propeller rotation

    rotor_angle = rotor_angle + ...
        [1;-1;1;-1]*20*dt;

    % Update drone

    H = draw_quadcopter_3d( ...
        position, eta, H, rotor_angle);

    title(sprintf( ...
        ['ANKA V3 - 3D Visualization | ' ...
         'Time: %.2f s'], tk));

    drawnow;

    pause(dt);

end

fprintf('\n3D VISUALIZATION TEST COMPLETED.\n');
