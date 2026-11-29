
function [pos_ref, vel_ref, acc_ref, yaw_ref] = ...
    mission_reference(t)

    % Mission waypoints
    home = [0; 0; 2];

    pickup = [2; 1; 1];

    lift = [2; 1; 3];

    transport = [5; -2; 3];

    delivery = [5; -2; 1];

    % Desired yaw angle
    yaw_ref = 0;

    % Default stationary references
    vel_ref = zeros(3,1);
    acc_ref = zeros(3,1);

    if t < 3

        % Initial hovering
        pos_ref = home;

    elseif t < 8

        % Smooth approach to pickup position
        [pos_ref, vel_ref, acc_ref] = ...
            trajectory_generator(t, 3, 8, ...
                                 home, pickup);

    elseif t < 16

        % Stabilisation and payload attachment
        pos_ref = pickup;

    elseif t < 21

        % Smooth payload lifting
        [pos_ref, vel_ref, acc_ref] = ...
            trajectory_generator(t, 16, 21, ...
                                 pickup, lift);

    elseif t < 24

        % Stabilisation before transport
        pos_ref = lift;

    elseif t < 31

        % Smooth payload transport
        [pos_ref, vel_ref, acc_ref] = ...
            trajectory_generator(t, 24, 31, ...
                                 lift, transport);

    elseif t < 36

        % Stabilisation above destination
        pos_ref = transport;

    elseif t < 41

        % Smooth descent
        [pos_ref, vel_ref, acc_ref] = ...
            trajectory_generator(t, 36, 41, ...
                                 transport, delivery);

    elseif t < 48

        % Stabilisation and payload release
        pos_ref = delivery;

    elseif t < 56

        % Smooth return to home
        [pos_ref, vel_ref, acc_ref] = ...
            trajectory_generator(t, 48, 56, ...
                                 delivery, home);

    else

        % Final hovering
        pos_ref = home;

    end

end

