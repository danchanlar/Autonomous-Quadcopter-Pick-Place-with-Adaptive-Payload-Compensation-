
function [F_hat, F_raw] = disturbance_observer( ...
    F_hat, acceleration_measured, ...
    eta, T_actual, m_hat, dt, P)

    %% BODY-TO-WORLD ROTATION

    R = rotation_matrix( ...
        eta(1), eta(2), eta(3));

    %% ACTUAL THRUST VECTOR

    F_thrust = R*[0; 0; T_actual];

    %% RAW DISTURBANCE ESTIMATION

    F_raw = m_hat * ...
        (acceleration_measured(:) ...
        + [0; 0; P.g]) ...
        - F_thrust;

    % Horizontal disturbance estimation only
    F_raw(3) = 0;

    %% LOW-PASS FILTER

    alpha = 1-exp(-dt/P.dob_tau);

    F_hat = F_hat ...
          + alpha*(F_raw-F_hat);

    %% DISTURBANCE ESTIMATION LIMIT

    horizontal_norm = norm(F_hat(1:2));

    if horizontal_norm > P.dob_force_max

        F_hat(1:2) = F_hat(1:2) ...
            * P.dob_force_max ...
            / horizontal_norm;

    end

    F_hat(3) = 0;

end

