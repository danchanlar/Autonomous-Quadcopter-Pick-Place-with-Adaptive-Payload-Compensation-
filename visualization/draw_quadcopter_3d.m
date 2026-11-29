function H = draw_quadcopter_3d(position, eta, H, rotor_angle)

    if nargin < 3
        H = [];
    end

    if nargin < 4
        rotor_angle = zeros(4,1);
    end

    position = position(:);
    eta = eta(:);

    %% VISUAL GEOMETRY PARAMETERS

    L = 0.25;
    body_length = 0.20;
    body_width = 0.16;
    body_height = 0.08;

    rotor_radius = 0.11;
    motor_radius = 0.035;

    gripper_length = 0.15;
    cup_radius = 0.045;

    rotor_centers = L/sqrt(2) * ...
        [ 1, -1, -1,  1;
          1,  1, -1, -1;
          0,  0,  0,  0 ];

    rotor_centers(3,:) = 0.045;

    %% ROTATION MATRIX

    phi   = eta(1);
    theta = eta(2);
    psi   = eta(3);

    Rx = [1, 0, 0;
          0, cos(phi), -sin(phi);
          0, sin(phi), cos(phi)];

    Ry = [cos(theta), 0, sin(theta);
          0, 1, 0;
          -sin(theta), 0, cos(theta)];

    Rz = [cos(psi), -sin(psi), 0;
          sin(psi), cos(psi), 0;
          0, 0, 1];

    R = Rz * Ry * Rx;

    %% CREATE GRAPHICS OBJECTS

    if isempty(H)

        hold on;

        H.body = patch( ...
            'Vertices', zeros(8,3), ...
            'Faces', [1 2 3 4;
                      5 6 7 8;
                      1 2 6 5;
                      2 3 7 6;
                      3 4 8 7;
                      4 1 5 8], ...
            'FaceColor', [0.15 0.23 0.33], ...
            'EdgeColor', [0.05 0.05 0.05]);

        H.arm = cell(4,1);
        H.motor = cell(4,1);
        H.rotor = cell(4,1);
        H.blade = cell(4,1);
        H.leg = cell(4,1);

        for i = 1:4

            H.arm{i} = plot3(0,0,0, ...
                'Color', [0.25 0.30 0.35], ...
                'LineWidth', 5);

            H.motor{i} = patch( ...
                'XData', 0, ...
                'YData', 0, ...
                'ZData', 0, ...
                'FaceColor', [0.30 0.30 0.30]);

            H.rotor{i} = patch( ...
                'XData', 0, ...
                'YData', 0, ...
                'ZData', 0, ...
                'FaceColor', [0.45 0.70 0.95], ...
                'FaceAlpha', 0.20, ...
                'EdgeColor', [0.20 0.40 0.65]);

            H.blade{i} = plot3(0,0,0, ...
                'Color', [0.10 0.10 0.10], ...
                'LineWidth', 3);

            H.leg{i} = plot3(0,0,0, ...
                'Color', [0.45 0.45 0.45], ...
                'LineWidth', 3);

        end

        H.gripper = plot3(0,0,0, ...
            'k', 'LineWidth', 5);

        H.cup = patch( ...
            'XData', 0, ...
            'YData', 0, ...
            'ZData', 0, ...
            'FaceColor', [0.15 0.15 0.15]);

        H.front = plot3(0,0,0, ...
            'r', 'LineWidth', 4);

    end

    %% CENTRAL BODY

    a = body_length/2;
    b = body_width/2;
    c = body_height/2;

    V = [-a -b -c;
          a -b -c;
          a  b -c;
         -a  b -c;
         -a -b  c;
          a -b  c;
          a  b  c;
         -a  b  c]';

    V = R*V + position;

    set(H.body, 'Vertices', V');

    %% ARMS, MOTORS AND PROPELLERS

    angle = linspace(0,2*pi,50);

    for i = 1:4

        center = rotor_centers(:,i);

        % Arm

        A = [zeros(3,1), center];

        A = R*A + position;

        set(H.arm{i}, ...
            'XData', A(1,:), ...
            'YData', A(2,:), ...
            'ZData', A(3,:));

        % Motor

        M = [motor_radius*cos(angle);
             motor_radius*sin(angle);
             zeros(size(angle))];

        M = M + center;

        M = R*M + position;

        set(H.motor{i}, ...
            'XData', M(1,:), ...
            'YData', M(2,:), ...
            'ZData', M(3,:));

        % Rotor disk

        D = [rotor_radius*cos(angle);
             rotor_radius*sin(angle);
             0.025*ones(size(angle))];

        D = D + center;

        D = R*D + position;

        set(H.rotor{i}, ...
            'XData', D(1,:), ...
            'YData', D(2,:), ...
            'ZData', D(3,:));

        % Rotating propeller blade

        beta = rotor_angle(i);

        B = rotor_radius * ...
            [-cos(beta), cos(beta);
             -sin(beta), sin(beta);
              0,         0];

        B = B + center + [0;0;0.03];

        B = R*B + position;

        set(H.blade{i}, ...
            'XData', B(1,:), ...
            'YData', B(2,:), ...
            'ZData', B(3,:));

        % Landing legs

        s = sign(center(1));
        q = sign(center(2));

        J = [s*a, s*0.15;
             q*b, q*0.14;
             -c, -0.12];

        J = R*J + position;

        set(H.leg{i}, ...
            'XData', J(1,:), ...
            'YData', J(2,:), ...
            'ZData', J(3,:));

    end

    %% VACUUM GRIPPER

    G = [0, 0;
         0, 0;
         -c, -gripper_length];

    G = R*G + position;

    set(H.gripper, ...
        'XData', G(1,:), ...
        'YData', G(2,:), ...
        'ZData', G(3,:));

    C = [cup_radius*cos(angle);
         cup_radius*sin(angle);
         -gripper_length*ones(size(angle))];

    C = R*C + position;

    set(H.cup, ...
        'XData', C(1,:), ...
        'YData', C(2,:), ...
        'ZData', C(3,:));

    %% FRONT DIRECTION INDICATOR

    F = [a, a+0.08;
         0, 0;
         c, c];

    F = R*F + position;

    set(H.front, ...
        'XData', F(1,:), ...
        'YData', F(2,:), ...
        'ZData', F(3,:));

end
