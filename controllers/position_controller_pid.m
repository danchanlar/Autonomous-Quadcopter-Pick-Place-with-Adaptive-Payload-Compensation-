
function [T, eta_ref, I, D] = ...
    position_controller_pid( ...
        X, pos_ref, vel_ref, acc_ref, ...
        yaw_ref, m_hat, I, ...
        motor_saturated_prev, P)

    %% CURRENT STATE

    pos = X(1:3);
    vel = X(7:9);

    phi = X(4);
    theta = X(5);

    %% TRACKING ERRORS

    ep = pos_ref(:) - pos;
    ev = vel_ref(:) - vel;

    %% PROPORTIONAL AND DERIVATIVE CONTROL

    a_pd = acc_ref(:) ...
         + P.Kp_pos .* ep ...
         + P.Kd_pos .* ev;

    %% VERTICAL ACCELERATION LIMIT

    az = max(-P.max_acc_z, ...
         min(a_pd(3), P.max_acc_z));

    vertical_force = P.g + az;

    %% HORIZONTAL ACCELERATION LIMIT

    axy_limit = min( ...
        P.max_acc_xy, ...
        vertical_force*tan(P.max_tilt));

    %% CANDIDATE INTEGRAL UPDATE

    I_candidate = I + P.dt*ep;

    % Bounded integral state
    I_candidate = max( ...
        -P.integral_limit, ...
        min(I_candidate,P.integral_limit));

    % No vertical integral action
    I_candidate(3) = 0;

    %% CANDIDATE ACCELERATION

    a_old = a_pd + P.Ki_pos .* I;

    a_candidate = a_pd ...
                + P.Ki_pos .* I_candidate;

    old_norm = norm(a_old(1:2));

    candidate_norm = ...
        norm(a_candidate(1:2));

    %% ANTI-WINDUP

    % Allow integration if:
    % 1. The requested acceleration is feasible
    % 2. Or integration reduces an existing saturation

    acceleration_ok = ...
        candidate_norm <= axy_limit ...
        || candidate_norm < old_norm;

    if ~motor_saturated_prev && acceleration_ok

        I = I_candidate;

    end

    %% FINAL PID ACCELERATION

    acc_cmd = a_pd + P.Ki_pos .* I;

    acc_cmd(3) = az;

    axy = acc_cmd(1:2);

    horizontal_saturated = ...
        norm(axy) > axy_limit;

    if horizontal_saturated

        axy = axy * axy_limit/norm(axy);

    end

    acc_cmd(1:2) = axy;

    %% DESIRED THRUST VECTOR

    F_des = m_hat * ...
        [acc_cmd(1);
         acc_cmd(2);
         vertical_force];

    b3_des = F_des/norm(F_des);

    %% DESIRED ROLL ANGLE

    sin_phi = ...
        b3_des(1)*sin(yaw_ref) ...
        - b3_des(2)*cos(yaw_ref);

    sin_phi = max(-1,min(1,sin_phi));

    phi_ref = asin(sin_phi);

    %% DESIRED PITCH ANGLE

    theta_ref = atan2( ...
        b3_des(1)*cos(yaw_ref) ...
        + b3_des(2)*sin(yaw_ref), ...
        b3_des(3));

    eta_ref = [phi_ref;
               theta_ref;
               yaw_ref];

    %% ADAPTIVE THRUST

    tilt_factor = cos(phi)*cos(theta);

    T_raw = m_hat*vertical_force ...
            / max(tilt_factor,0.2);

    T = max(P.Tmin,min(T_raw,P.Tmax));

    %% DIAGNOSTICS

    D.position_error = ep;

    D.velocity_error = ev;

    D.integral_state = I;

    D.integral_acceleration = ...
        P.Ki_pos .* I;

    D.commanded_acceleration = acc_cmd;

    D.horizontal_saturated = ...
        horizontal_saturated;

    D.thrust_saturated = ...
        abs(T-T_raw) > 1e-9;

end

