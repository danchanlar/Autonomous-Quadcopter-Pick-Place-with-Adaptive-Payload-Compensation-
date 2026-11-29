
function [omega, saturated] = motor_allocation(T, tau, P)

    % Motor parameters
    kf = P.kf;
    km = P.km;

    % Projected arm length
    a = P.arm_length / sqrt(2);

    % Motor allocation matrix
    A = [kf,       kf,       kf,       kf;
         a*kf,    -a*kf,    -a*kf,     a*kf;
        -a*kf,    -a*kf,     a*kf,     a*kf;
        -km,       km,      -km,       km];

    % Desired control input
    u = [T; tau(:)];

    % Calculate squared motor speeds
    omega_squared = A \ u;

    % Check motor saturation
    saturated = any(omega_squared < 0) || ...
                any(omega_squared > P.omega_max^2);

    % Enforce physical motor limits
    omega_squared = max(0, ...
        min(omega_squared, P.omega_max^2));

    % Individual motor angular velocities
    omega = sqrt(omega_squared);

end

