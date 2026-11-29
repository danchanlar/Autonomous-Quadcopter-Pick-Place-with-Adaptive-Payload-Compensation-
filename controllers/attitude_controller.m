
function tau = attitude_controller( ...
    eta, omega, eta_ref, J_hat, P)

    % Orientation tracking error
    e = eta_ref(:) - eta(:);

    % Wrap angular errors to [-pi, pi]
    e = atan2(sin(e), cos(e));

    % Desired angular acceleration
    alpha_cmd = P.Kp_att .* e ...
                - P.Kd_att .* omega;

    % Gyroscopic compensation
    gyro = cross(omega, J_hat * omega);

    % Required control torques
    tau = J_hat * alpha_cmd + gyro;

end

