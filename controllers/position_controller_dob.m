
function [T_des, eta_ref, D] = ...
    position_controller_dob( ...
        X, pos_ref, vel_ref, acc_ref, ...
        yaw_ref, m_hat, F_hat, P)

    %% DISTURBANCE COMPENSATION

    compensation = -F_hat(:) ...
                   / max(m_hat,1e-6);

    % Horizontal compensation only
    compensation(3) = 0;

    %% COMPENSATION LIMIT

    compensation_norm = ...
        norm(compensation(1:2));

    if compensation_norm > P.dob_acc_max

        compensation(1:2) = ...
            compensation(1:2) ...
            * P.dob_acc_max ...
            / compensation_norm;

    end

    %% CORRECTED ACCELERATION REFERENCE

    acc_corrected = acc_ref(:) ...
                  + compensation;

    %% ORIGINAL ADAPTIVE PD CONTROLLER

    [T_des, eta_ref] = ...
        position_controller( ...
            X, pos_ref, vel_ref, ...
            acc_corrected, yaw_ref, ...
            m_hat, P);

    %% DIAGNOSTICS

    D.compensation = compensation;

    D.estimated_disturbance = F_hat;

    D.corrected_acceleration = ...
        acc_corrected;

end

