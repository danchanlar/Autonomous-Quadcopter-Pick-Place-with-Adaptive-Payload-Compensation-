
function [contact, D] = contact_detection( ...
    X, object_top, P)

    % Unloaded drone position
    pos = X(1:3);

    % Drone orientation
    eta = X(4:6);

    % Linear and angular velocity
    vel = X(7:9);
    omega = X(10:12);

    % Body-to-world rotation
    R = rotation_matrix(eta(1), ...
                        eta(2), eta(3));

    % Suction cup body-frame offset
    r_cup = [0; 0; -P.cup_offset];

    % Suction cup world-frame position
    cup_position = pos + R*r_cup;

    % Suction cup world-frame velocity
    cup_velocity = vel ...
                   + R*cross(omega,r_cup);

    % Position error
    position_error = cup_position ...
                     - object_top(:);

    % Horizontal alignment
    horizontal_error = ...
        norm(position_error(1:2));

    % Vertical separation
    vertical_error = abs(position_error(3));

    % Suction cup speed
    cup_speed = norm(cup_velocity);

    % Combined inclination
    cos_tilt = max(-1,min(1,R(3,3)));

    tilt = acos(cos_tilt);

    % Individual contact conditions
    position_ok = ...
        horizontal_error <= P.contact_pos_tol ...
        && vertical_error <= P.contact_pos_tol;

    velocity_ok = ...
        cup_speed <= P.contact_vel_tol;

    angle_ok = ...
        tilt <= P.contact_angle_tol;

    % Final contact decision
    contact = position_ok ...
              && velocity_ok ...
              && angle_ok;

    % Diagnostic information
    D.cup_position = cup_position;
    D.cup_velocity = cup_velocity;

    D.horizontal_error = horizontal_error;
    D.vertical_error = vertical_error;

    D.speed = cup_speed;
    D.tilt = tilt;

    D.position_ok = position_ok;
    D.velocity_ok = velocity_ok;
    D.angle_ok = angle_ok;

end

