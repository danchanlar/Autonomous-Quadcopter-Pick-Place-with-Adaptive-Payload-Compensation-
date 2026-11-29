
function T = adaptive_altitude_controller( ...
    z, vz, z_ref, vz_ref, az_ref, m_hat, P)

    % Position tracking error
    ez = z_ref - z;

    % Velocity tracking error
    evz = vz_ref - vz;

    % Desired vertical acceleration
    az_cmd = az_ref ...
             + P.Kp_z * ez ...
             + P.Kd_z * evz;

    % Adaptive thrust calculation
    T = m_hat * (P.g + az_cmd);

    % Thrust saturation
    T = max(P.Tmin, min(T, P.Tmax));

end

