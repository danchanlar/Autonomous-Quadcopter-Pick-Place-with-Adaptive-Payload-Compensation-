
function [T, eta_ref] = position_controller( ...
    X, pos_ref, vel_ref, acc_ref, ...
    yaw_ref, m_hat, P)

    % Current state
    pos = X(1:3);
    vel = X(7:9);

    phi = X(4);
    theta = X(5);

    % Position and velocity errors
    ep = pos_ref(:) - pos;
    ev = vel_ref(:) - vel;

    % Desired acceleration
    acc_cmd = acc_ref(:) ...
              + P.Kp_pos .* ep ...
              + P.Kd_pos .* ev;

    % Limit vertical acceleration
    acc_cmd(3) = max(-P.max_acc_z, ...
                     min(acc_cmd(3), P.max_acc_z));

    % Required vertical specific force
    vertical_force = P.g + acc_cmd(3);

    % Horizontal acceleration
    axy = acc_cmd(1:2);

    % Limit horizontal acceleration using tilt constraint
    axy_limit = min(P.max_acc_xy, ...
                    vertical_force * tan(P.max_tilt));

    if norm(axy) > axy_limit

        axy = axy * axy_limit / norm(axy);

    end

    acc_cmd(1:2) = axy;

    % Desired thrust vector
    F_des = m_hat * ...
        [acc_cmd(1);
         acc_cmd(2);
         vertical_force];

    % Desired body Z-axis
    b3_des = F_des / norm(F_des);

    % Desired roll
    sin_phi = b3_des(1)*sin(yaw_ref) ...
              - b3_des(2)*cos(yaw_ref);

    sin_phi = max(-1, min(sin_phi, 1));

    phi_ref = asin(sin_phi);

    % Desired pitch
    theta_ref = atan2( ...
        b3_des(1)*cos(yaw_ref) ...
        + b3_des(2)*sin(yaw_ref), ...
        b3_des(3));

    % Desired orientation
    eta_ref = [phi_ref;
               theta_ref;
               yaw_ref];

    % Actual vertical thrust projection
    tilt_factor = cos(phi)*cos(theta);

    % Adaptive total thrust
    T = m_hat * vertical_force ...
        / max(tilt_factor, 0.2);

    % Thrust saturation
    T = max(P.Tmin, min(T, P.Tmax));

end

