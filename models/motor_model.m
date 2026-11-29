
function [T, tau] = motor_model(omega, P)

    % Enforce motor speed limits
    omega = max(0, min(omega(:), P.omega_max));

    % Individual motor thrusts
    F = P.kf * omega.^2;

    % Projected arm length
    a = P.arm_length / sqrt(2);

    % Total thrust
    T = sum(F);

    % Roll torque
    tau_phi = a * (F(1) - F(2) - F(3) + F(4));

    % Pitch torque
    tau_theta = a * (-F(1) - F(2) + F(3) + F(4));

    % Yaw torque
    tau_psi = P.km * ...
        (-omega(1)^2 + omega(2)^2 ...
         -omega(3)^2 + omega(4)^2);

    tau = [tau_phi;
           tau_theta;
           tau_psi];

end

